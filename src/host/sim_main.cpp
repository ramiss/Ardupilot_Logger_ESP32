// Host build of the logger: identical LogReceiver / LogWriter / SpscRing code
// as the ESP32 firmware, with a TCP socket in place of the UART and a local
// directory in place of the SD card. Two threads, like the firmware:
//   main thread   = fc_link task (socket -> parser -> LogReceiver)
//   writer thread = sd_write task (SpscRing -> LogWriter)
//
//   logger_sim --listen 5770 --sd ./sim_sd              (harness connects to it)
//   logger_sim --connect 127.0.0.1:5763 --sd ./sim_sd   (connect to SITL SERIAL3)
//
// Fault injection for tests:
//   --stall-every S --stall-ms MS   writer thread freezes MS ms every S s (slow SD)
//   --sd-fail-at S  --sd-fail-for S writes fail / mount fails during that window
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
#define SOCK_INVALID INVALID_SOCKET
#define sock_close closesocket
#else
#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <signal.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
#define SOCK_INVALID (-1)
#define sock_close close
#endif

#include "lc_config.h"
#include "lc_mavlink.h"
#include "lc_posix.h"
#include "log_receiver.h"
#include "log_writer.h"
#include "spsc_ring.h"

static std::chrono::steady_clock::time_point g_t0 = std::chrono::steady_clock::now();
static uint32_t now_ms() {
    return (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - g_t0).count();
}
static uint64_t now_us() {
    return (uint64_t)std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - g_t0).count();
}

static std::mutex g_print_mutex;
static void text_line(void*, const char* line) {
    std::lock_guard<std::mutex> lk(g_print_mutex);
    printf("[%9.3f] %s\n", now_ms() / 1000.0, line);
    fflush(stdout);
}

struct Options {
    int listen_port = 0;
    std::string connect_host;
    int connect_port = 0;
    std::string sd_dir = "sim_sd";
    double stall_every_s = 0, stall_ms = 0;
    double sd_fail_at_s = -1, sd_fail_for_s = 0;
    double run_seconds = 0;
    double status_s = 5;
};
static Options g_opt;

static WriterStatus g_ws;
static RuntimeConfig g_cfg;
static ReceiverStatus g_rs;
static uint32_t g_ring_mem[LC_RING_BYTES / 4];
static SpscRing g_ring;
static LogReceiver g_rx;
static LogWriter g_writer;
static std::atomic<bool> g_quit{false};
static sock_t g_sock = SOCK_INVALID;

// ---------------------------------------------------------------------------
// "SD card" = a directory
// ---------------------------------------------------------------------------

static bool sd_fault_active() {
    if (g_opt.sd_fail_at_s < 0) return false;
    const double t = now_ms() / 1000.0;
    return t >= g_opt.sd_fail_at_s && t < g_opt.sd_fail_at_s + g_opt.sd_fail_for_s;
}

static bool sim_mount(void*) {
    if (sd_fault_active()) return false;
    lc_mkdir(g_opt.sd_dir.c_str());
    return true;
}
static void sim_unmount(void*) {}
static uint32_t sim_millis(void*) { return now_ms(); }

// SD fault injection: when the fault window opens, the writer thread closes
// the log files' descriptors under LogWriter, so its next write/fsync fails
// the way a pulled card does; mount() also fails until the window ends.
static void writer_thread() {
    LogWriter::Platform p{};
    p.mount = sim_mount;
    p.unmount = sim_unmount;
    p.text = text_line;
    p.millis = sim_millis;
    p.ctx = nullptr;
    static std::string root;
    root = g_opt.sd_dir;
    p.root = root.c_str();
    g_writer.init(&g_ring, &g_ws, p, &g_cfg, &g_rs);

    double next_stall = g_opt.stall_every_s > 0 ? g_opt.stall_every_s : 1e18;
    bool fault_fired = false;
    while (!g_quit) {
        const double t = now_ms() / 1000.0;
        if (t >= next_stall) {
            next_stall += g_opt.stall_every_s;
            text_line(nullptr, "sim: writer stall (slow SD)");
            std::this_thread::sleep_for(std::chrono::milliseconds((int)g_opt.stall_ms));
        }
        if (!fault_fired && sd_fault_active()) {
            fault_fired = true;
            text_line(nullptr, "sim: SD fault injected (card pulled)");
            // Invalidate the writer's open files: the next write/fsync fails.
            for (int fd = 3; fd < 256; fd++) {
                struct stat st;
                if (fstat(fd, &st) == 0 && (st.st_mode & S_IFMT) == S_IFREG) close(fd);
            }
        }
        if (!g_writer.service()) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

// ---------------------------------------------------------------------------
// Link
// ---------------------------------------------------------------------------

static void link_send(void*, const uint8_t* buf, uint16_t len) {
    if (g_sock == SOCK_INVALID) return;
    int off = 0;
    while (off < len) {
        const int n = (int)send(g_sock, (const char*)buf + off, len - off, 0);
        if (n <= 0) return;
        off += n;
    }
}

static sock_t open_listener(int port) {
    sock_t s = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof(one));
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = htons((uint16_t)port);
    if (bind(s, (sockaddr*)&a, sizeof(a)) != 0 || listen(s, 1) != 0) {
        fprintf(stderr, "cannot listen on port %d\n", port);
        exit(1);
    }
    return s;
}

static sock_t try_connect(const std::string& host, int port) {
    addrinfo hints{}, *res = nullptr;
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    char ps[16];
    snprintf(ps, sizeof(ps), "%d", port);
    if (getaddrinfo(host.c_str(), ps, &hints, &res) != 0 || !res) return SOCK_INVALID;
    sock_t s = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (connect(s, res->ai_addr, (int)res->ai_addrlen) != 0) {
        sock_close(s);
        s = SOCK_INVALID;
    }
    freeaddrinfo(res);
    return s;
}

static void set_nodelay(sock_t s) {
    int one = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char*)&one, sizeof(one));
}

static void print_status() {
    char line[400];
    snprintf(line, sizeof(line),
             "STATUS session=%u file=%08u seq=%u bin=%u tlog=%u blocks=%u acks=%u nacks=%u "
             "recovered=%u abandoned=%u dups=%u deferred=%u drop_bin=%u drop_tlog=%u orphans=%u "
             "sd=%u io_err=%u remounts=%u late=%u fixups=%u queue=%u stops=%u starts=%u fc_reboots=%u crc_err=%u",
             g_rs.session_active.load(), g_ws.file_number.load(), g_rs.session_highest_seq.load(),
             g_ws.bin_bytes.load(), g_ws.tlog_bytes.load(), g_rs.blocks_rx.load(), g_rs.acks_sent.load(),
             g_rs.nacks_sent.load(), g_rs.recovered.load(), g_rs.abandoned.load(), g_rs.duplicates.load(),
             g_rs.acks_deferred.load(), g_rs.dropped_bin_bytes.load() + g_ws.discarded_bin_bytes.load(),
             g_rs.dropped_tlog_bytes.load() + g_ws.discarded_tlog_bytes.load(), g_rs.orphan_blocks.load(),
             g_ws.sd_state.load(), g_ws.io_errors.load(), g_ws.remounts.load(), g_ws.late_blocks.load(),
             g_ws.fixups_done.load(), g_ring.used(), g_rs.stops_sent.load(), g_rs.starts_sent.load(),
             g_rs.fc_reboots.load(), g_rs.parse_errors.load());
    text_line(nullptr, line);
}

static void usage() {
    fprintf(stderr,
            "usage: logger_sim (--listen PORT | --connect HOST:PORT) [--sd DIR]\n"
            "                  [--stall-every S --stall-ms MS] [--sd-fail-at S --sd-fail-for S]\n"
            "                  [--run-seconds S] [--status-every S]\n"
            "                  [--close-after-disarm S] [--idle-close S] [--sync-armed-ms MS]\n"
            "                  [--sync-disarmed-ms MS] [--no-tlog-blocks]   (the web-page settings)\n");
    exit(2);
}

int main(int argc, char** argv) {
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&]() -> std::string { if (i + 1 >= argc) usage(); return argv[++i]; };
        if (a == "--listen") g_opt.listen_port = atoi(next().c_str());
        else if (a == "--connect") {
            std::string hp = next();
            size_t c = hp.rfind(':');
            if (c == std::string::npos) usage();
            g_opt.connect_host = hp.substr(0, c);
            g_opt.connect_port = atoi(hp.c_str() + c + 1);
        } else if (a == "--sd") g_opt.sd_dir = next();
        else if (a == "--stall-every") g_opt.stall_every_s = atof(next().c_str());
        else if (a == "--stall-ms") g_opt.stall_ms = atof(next().c_str());
        else if (a == "--sd-fail-at") g_opt.sd_fail_at_s = atof(next().c_str());
        else if (a == "--sd-fail-for") g_opt.sd_fail_for_s = atof(next().c_str());
        else if (a == "--run-seconds") g_opt.run_seconds = atof(next().c_str());
        else if (a == "--status-every") g_opt.status_s = atof(next().c_str());
        else if (a == "--close-after-disarm") g_cfg.close_after_disarm_ms = (uint32_t)(atof(next().c_str()) * 1000);
        else if (a == "--idle-close") g_cfg.idle_close_ms = (uint32_t)(atof(next().c_str()) * 1000);
        else if (a == "--sync-armed-ms") g_cfg.sync_armed_ms = (uint32_t)atoi(next().c_str());
        else if (a == "--sync-disarmed-ms") g_cfg.sync_disarmed_ms = (uint32_t)atoi(next().c_str());
        else if (a == "--no-tlog-blocks") g_cfg.tlog_include_blocks = 0;
        else usage();
    }
    if (!g_opt.listen_port && !g_opt.connect_port) usage();

#if defined(_WIN32)
    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);
#else
    signal(SIGPIPE, SIG_IGN);
#endif

    g_ring.init((uint8_t*)g_ring_mem, sizeof(g_ring_mem));
    std::thread wt(writer_thread);

    const mavlink_channel_t chan = MAVLINK_COMM_0;
    g_rx.init(&g_ring, &g_ws, &g_rs, &g_cfg, link_send, text_line, nullptr, chan, now_ms());

    sock_t listener = SOCK_INVALID;
    if (g_opt.listen_port) {
        listener = open_listener(g_opt.listen_port);
        text_line(nullptr, ("sim: listening on 127.0.0.1:" + std::to_string(g_opt.listen_port)).c_str());
    }

    mavlink_message_t msg;
    mavlink_status_t st;
    uint32_t next_status = now_ms() + (uint32_t)(g_opt.status_s * 1000);
    uint32_t next_connect_try = 0;
    uint8_t buf[2048];

    while (!g_quit) {
        const uint32_t t = now_ms();
        if (g_opt.run_seconds > 0 && t / 1000.0 > g_opt.run_seconds) break;

        if (g_sock == SOCK_INVALID) {
            if (listener != SOCK_INVALID) {
                fd_set rf;
                FD_ZERO(&rf);
                FD_SET(listener, &rf);
                timeval tv{0, 5000};
                if (select((int)listener + 1, &rf, nullptr, nullptr, &tv) > 0) {
                    g_sock = accept(listener, nullptr, nullptr);
                    if (g_sock != SOCK_INVALID) { set_nodelay(g_sock); text_line(nullptr, "sim: link connected"); }
                }
            } else if ((int32_t)(t - next_connect_try) >= 0) {
                next_connect_try = t + 1000;
                g_sock = try_connect(g_opt.connect_host, g_opt.connect_port);
                if (g_sock != SOCK_INVALID) { set_nodelay(g_sock); text_line(nullptr, "sim: connected to FC"); }
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        } else {
            fd_set rf;
            FD_ZERO(&rf);
            FD_SET(g_sock, &rf);
            timeval tv{0, 5000};   // same 5 ms read timeout as the firmware's uart_read_bytes
            if (select((int)g_sock + 1, &rf, nullptr, nullptr, &tv) > 0) {
                const int n = (int)recv(g_sock, (char*)buf, sizeof(buf), 0);
                if (n <= 0) {
                    text_line(nullptr, "sim: link closed");
                    sock_close(g_sock);
                    g_sock = SOCK_INVALID;
                } else {
                    for (int i = 0; i < n; i++) {
                        if (mavlink_parse_char(chan, buf[i], &msg, &st)) g_rx.on_message(msg, now_ms(), now_us());
                    }
                    g_rs.parse_errors.store(mavlink_get_channel_status(chan)->packet_rx_drop_count);
                }
            }
        }
        // The receiver runs whether or not the link is up, exactly like the firmware.
        g_rx.tick(now_ms());

        if ((int32_t)(now_ms() - next_status) >= 0) {
            next_status = now_ms() + (uint32_t)(g_opt.status_s * 1000);
            print_status();
        }
    }
    print_status();
    g_quit = true;
    wt.join();
    if (g_sock != SOCK_INVALID) sock_close(g_sock);
    return 0;
}
