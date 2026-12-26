#include <array>
#include <algorithm>
// Verilator harness: runs vision_tracker on a frames.bin, writes settings over AXI,
// reads the status registers after every frame (like vision.py does) -> CSV.
#include "Vvision_tracker.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <vector>
#include <string>

static Vvision_tracker* t;
static uint64_t cycles = 0;
static void tick() { t->clk = 0; t->eval(); t->clk = 1; t->eval(); cycles++; }

static void axi_write(uint32_t a, uint32_t d) {
    t->s_axi_awaddr = a; t->s_axi_awvalid = 1; t->s_axi_wdata = d; t->s_axi_wvalid = 1;
    t->s_axi_wstrb = 0xF; t->s_axi_bready = 1;
    for (int i = 0; i < 50 && !t->s_axi_awready; i++) tick();
    tick();                                         // handshake edge
    t->s_axi_awvalid = 0; t->s_axi_wvalid = 0;
    for (int i = 0; i < 50 && !t->s_axi_bvalid; i++) tick();
    tick(); t->s_axi_bready = 0;
}
static uint32_t axi_read(uint32_t a) {
    t->s_axi_araddr = a; t->s_axi_arvalid = 1; t->s_axi_rready = 1;
    for (int i = 0; i < 50 && !t->s_axi_arready; i++) tick();
    tick();
    t->s_axi_arvalid = 0;
    for (int i = 0; i < 50 && !t->s_axi_rvalid; i++) tick();
    uint32_t d = t->s_axi_rdata;
    tick(); t->s_axi_rready = 0;
    return d;
}

int main(int argc, char** argv) {
    // usage: harness frames.bin nframes regs.txt out.csv
    //   regs.txt lines: "<frame> <addr> <value>"  (frame -1 = before streaming)
    if (argc < 5) { fprintf(stderr, "usage\n"); return 1; }
    Verilated::commandArgs(argc, argv);
    t = new Vvision_tracker;
    const int W = 640, H = 400, HBLANK = 16, VBLANK = 4000;
    int nframes = atoi(argv[2]);
    FILE* fb = fopen(argv[1], "rb");
    std::vector<uint8_t> frame(W * H);
    struct RW { int f; uint32_t a, d; };
    std::vector<RW> rw;
    FILE* fr = fopen(argv[3], "r");
    int ff; unsigned aa, dd;
    while (fscanf(fr, "%d %x %x", &ff, &aa, &dd) == 3) rw.push_back({ff, aa, dd});
    fclose(fr);
    FILE* out = fopen(argv[4], "w");
    fprintf(out, "frame,found,mx,my,n,look,learning,seed,best,bg_ready,state,tx,ty,vx,vy,pred_ok,pred_y,pred_n,det_frame,partial,hit,bounce,k,gap,held,goal,hrod,hx,hy\n");

    t->resetn = 0; t->pix_valid = 0;
    for (int i = 0; i < 20; i++) tick();
    t->resetn = 1;
    for (int i = 0; i < 5; i++) tick();
    for (auto& r : rw) if (r.f < 0) axi_write(r.a, r.d);

    std::vector<std::array<uint32_t, 4>> expect;     // v6 log check
    for (int f = 0; f < nframes; f++) {
        for (auto& r : rw) if (r.f == f) axi_write(r.a, r.d);
        if (fread(frame.data(), 1, W * H, fb) != (size_t)(W * H)) break;
        for (int y = 0; y < H; y++) {
            for (int x = 0; x < W; x++) {
                t->pix_valid = 1; t->pix_data = frame[y * W + x];
                t->pix_x = x; t->pix_y = y;
                t->pix_sof = (x == 0 && y == 0); t->pix_eof = (x == W - 1 && y == H - 1);
                tick();
            }
            t->pix_valid = 0; t->pix_sof = 0; t->pix_eof = 0;
            for (int i = 0; i < HBLANK; i++) tick();
        }
        // wait for the tracker's answer for this frame, then read status like Linux
        bool got = false;
        for (int i = 0; i < VBLANK; i++) { if (t->trk_valid) got = true; tick(); if (got && i > 300) break; }
        uint32_t pos = axi_read(0x80), info = axi_read(0x84), tp = axi_read(0x88),
                 tv = axi_read(0x8C), pr = axi_read(0x90), fc = axi_read(0x94),
                 ti = axi_read(0x9C), hp = axi_read(0xC8), hi = axi_read(0xCC);
        // what the v6 track log should hold for this frame (see track_log.v)
        expect.push_back({
            (tp & 0x3FFF) | ((tp >> 16 & 0x3FFF) << 14) | ((tp >> 30 & 3) << 28) |
                ((pr >> 15 & 1) << 30) | ((pos >> 30 & 1u) << 31),
            tv,
            (pr & 0x3FFF) | ((pr >> 16 & 0xFFF) << 14) | ((pr >> 29 & 1) << 26) |
                ((pr >> 28 & 1) << 27) | ((ti & 0xF) << 28),
            (pos & 0x3FFF) | ((pos >> 16 & 0x3FFF) << 14) | ((info >> 27 & 1) << 28) |
                ((info >> 14 & 1) << 29) | ((info >> 12 & 3u) << 30)});
        auto s16 = [](uint32_t v) { return (int)(int16_t)(v & 0xFFFF); };
        fprintf(out, "%d,%u,%.4f,%.4f,%u,%u,%u,%u,%u,%u,%u,%.4f,%.4f,%.4f,%.4f,%u,%.4f,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.4f,%.4f\n",
                f, (pos >> 30) & 1, (pos & 0x3FFF) / 16.0, ((pos >> 16) & 0x3FFF) / 16.0,
                info & 0xFFF, (info >> 12) & 3, (info >> 14) & 1, (info >> 15) & 1, (info >> 16) & 0x7FF,
                (pos >> 31) & 1, (tp >> 30) & 3, (tp & 0x3FFF) / 16.0, ((tp >> 16) & 0x3FFF) / 16.0,
                s16(tv) / 256.0, s16(tv >> 16) / 256.0, (pr >> 15) & 1, (pr & 0x3FFF) / 16.0,
                (pr >> 16) & 0xFFF, fc & 0xFFFF, (info >> 27) & 1, (pr >> 29) & 1, (pr >> 28) & 1, ti & 0xF, (ti >> 4) & 0x1F,
                hi & 1, (hi >> 1) & 1, (hi >> 4) & 7, (hp & 0x3FFF) / 16.0, ((hp >> 16) & 0x3FFF) / 16.0);
    }
    fclose(out);

    // v6: read the track log back the way foos_hud.py does (LOG_RADDR once,
    // then 4 reads per record; the 4th read steps to the next record) and
    // compare it with what the status registers said each frame.
    if (axi_read(0x98) == 0x56495336) {
        uint32_t count = axi_read(0xB8), head = axi_read(0xB4) & 0x1FFF;
        uint32_t n = std::min<uint32_t>(std::min<uint32_t>(count, 8192), expect.size());
        axi_write(0xA0, (head - n) & 0x1FFF);
        int bad = 0;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t w[4];
            for (int j = 0; j < 4; j++) w[j] = axi_read(0xA4 + 4 * j);
            auto& e = expect[expect.size() - n + i];
            for (int j = 0; j < 4; j++)
                if (w[j] != e[j]) {
                    if (bad < 5) fprintf(stderr, "log record %u word %d: %08x, registers said %08x\n", i, j, w[j], e[j]);
                    bad++;
                }
        }
        fprintf(stderr, "LOGCHECK frames %zu log count %u checked %u mismatches %d\n",
                expect.size(), count, n, bad);
    }
    fprintf(stderr, "%llu cycles\n", (unsigned long long)cycles);
    delete t;
    return 0;
}
