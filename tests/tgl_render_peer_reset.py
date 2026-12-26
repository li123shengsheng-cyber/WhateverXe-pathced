"""Verify Gen12 shared Render-domain (RCS <-> CCS) peer reset preservation."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]

test_cpp = r'''
#include "kern_tgl_recovery.hpp"
#include "kern_tgl_render_peer_reset.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

struct FakeIO {
    std::map<uint32_t, uint32_t> regs;
    std::map<uint32_t, uint32_t> defaults;
    std::vector<std::pair<uint32_t, uint32_t>> writes;
    int wakeDepth = 0;
    int wakeCalls = 0;
    int resetPeerCalls = 0;
    uint8_t lastResetPeer = 255;
    bool haltReady = true;

    uint64_t barSize() const { return 0x1000000ULL; }
    void wake(bool on) { wakeDepth += on ? 1 : -1; ++wakeCalls; assert(wakeDepth >= 0); }
    uint32_t read(uint32_t reg) {
        assert(wakeDepth > 0);
        if ((reg == 0x1A0D0U || reg == 0x020D0U) && haltReady && (regs[reg] & 1U))
            return regs[reg] | 2U;
        auto it = regs.find(reg);
        return it == regs.end() ? 0U : it->second;
    }
    void write(uint32_t reg, uint32_t val) {
        assert(wakeDepth > 0);
        writes.push_back({reg, val});
        regs[reg] = val;
    }
    void delayUs(unsigned) {}
    uint32_t defaultResetValue(uint32_t reg) const {
        auto it = defaults.find(reg);
        return it == defaults.end() ? 0U : it->second;
    }
    bool resetPeerStreamer(uint8_t peer) {
        assert(wakeDepth > 0);
        ++resetPeerCalls;
        lastResetPeer = peer;
        return true;
    }
};

struct EntryBuf {
    uint8_t raw[0x24] {};
    void set(uint32_t reg, bool masked) {
        memcpy(raw, &reg, 4);
        raw[8] = masked ? 1 : 0;
    }
};

int main() {
    // 1. RCS (engine 0) reset preserves and restores CCS (peer 1) registers + CSB12 bit3 + IMR/HWSTAM.
    {
        EntryBuf ccsEntries[4];
        ccsEntries[0].set(0x1A080U, false); // CCS_HWS_PGA
        ccsEntries[1].set(0x1A0C0U, true);  // CCS_INSTPM
        ccsEntries[2].set(0x1A09CU, true);  // CCS_MI_MODE
        ccsEntries[3].set(0x1A29CU, true);  // CCS_GFX_MODE
        TGLRenderPeerReset::RegTable ccsTable {4, 4, &ccsEntries[0].raw[0]};

        FakeIO io;
        io.regs[0x1A080U] = 0x40005000U;
        io.regs[0x1A0C0U] = 0x00000010U;
        io.regs[0x1A09CU] = 0x00000200U;
        io.regs[0x1A29CU] = 0x00000000U; // bit3 must be enforced when csb12Enabled
        io.regs[0x1A0A8U] = 0x00000000U; // CCS_IMR
        io.regs[0x1A098U] = 0xFFFFFFFEU; // CCS_HWSTAM

        TGLRenderPeerReset::State s;
        TGLRenderPeerReset::beforeReset(s, 0, &ccsTable, io);
        assert(s.active && s.peerEngine == 1 && s.halted && s.savedCount == 6 && io.wakeDepth == 0);
        assert(io.regs[0x1A0D0U] == 0x10001U);

        // Simulate GDRST=0x2 wiping all CCS registers to 0.
        io.regs.clear();
        io.writes.clear();

        TGLRenderPeerReset::afterReset(s, true, true, io);
        assert(s.restored && s.csbReset && io.wakeDepth == 0);
        assert(io.resetPeerCalls == 1 && io.lastResetPeer == 1);
        assert(io.regs[0x1A080U] == 0x40005000U);
        assert(io.regs[0x1A0C0U] == 0xFFFF0010U);
        assert(io.regs[0x1A09CU] == 0xFFFF0200U);
        assert(io.regs[0x1A29CU] == 0xFFFF0008U); // bit3 + masked high 16 bits
        assert(io.regs[0x1A0A8U] == 0x00000000U);
        assert(io.regs[0x1A098U] == 0xFFFFFFFEU);
    }

    // 2. Failed RCS reset clears CCS RESET_CTL halt request and skips restore/CSB reset.
    {
        EntryBuf ccsEntries[1];
        ccsEntries[0].set(0x1A080U, false);
        TGLRenderPeerReset::RegTable ccsTable {1, 1, &ccsEntries[0].raw[0]};
        FakeIO io;
        io.regs[0x1A080U] = 0x40005000U;
        TGLRenderPeerReset::State s;
        TGLRenderPeerReset::beforeReset(s, 0, &ccsTable, io);
        assert(s.active);
        io.writes.clear();
        TGLRenderPeerReset::afterReset(s, false, true, io);
        assert(!s.restored && !s.csbReset && io.resetPeerCalls == 0 && io.wakeDepth == 0);
        assert(io.writes.size() == 1 && io.writes[0].first == 0x1A0D0U && io.writes[0].second == 0x10000U);
    }

    // 3. CCS (engine 1) reset preserves and restores RCS (peer 0) + honors defaultResetValue.
    {
        EntryBuf rcsEntries[2];
        rcsEntries[0].set(0x02080U, false);
        rcsEntries[1].set(0x0229CU, true);
        TGLRenderPeerReset::RegTable rcsTable {2, 2, &rcsEntries[0].raw[0]};
        FakeIO io;
        io.regs[0x02080U] = 0x40004000U;
        io.regs[0x0229CU] = 0x00000008U;
        io.regs[0x02098U] = 0x00000000U;
        io.defaults[0x0229CU] = 0x00000010U;
        TGLRenderPeerReset::State s;
        TGLRenderPeerReset::beforeReset(s, 1, &rcsTable, io);
        assert(s.active && s.peerEngine == 0 && s.savedCount == 3);
        io.regs.clear();
        TGLRenderPeerReset::afterReset(s, true, true, io);
        assert(s.restored && s.csbReset && io.lastResetPeer == 0);
        assert(io.regs[0x02080U] == 0x40004000U);
        assert(io.regs[0x0229CU] == 0xFFFF0018U); // default 0x10 | bit3 | masked
    }

    // 4. Non-render engines (BCS=2, VCS0=3, VCS2=4, VECS0=5) are complete no-ops.
    for (uint8_t eng : {2, 3, 4, 5, 255}) {
        EntryBuf dummy[1];
        dummy[0].set(0x1A080U, false);
        TGLRenderPeerReset::RegTable tbl {1, 1, &dummy[0].raw[0]};
        FakeIO io;
        TGLRenderPeerReset::State s;
        TGLRenderPeerReset::beforeReset(s, eng, &tbl, io);
        assert(!s.active && io.wakeCalls == 0 && io.writes.empty());
        TGLRenderPeerReset::afterReset(s, true, true, io);
        assert(io.wakeCalls == 0 && io.resetPeerCalls == 0);
    }

    puts("PASS: TGLRenderPeerReset RCS<->CCS shared render-domain preservation");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix='xe-render-peer-') as d:
    src = Path(d) / 'test.cpp'
    exe = Path(d) / 'test'
    src.write_text(test_cpp)
    subprocess.run([
        'clang++', '-std=c++17', '-O1', '-g', '-fsanitize=address,undefined',
        '-fno-omit-frame-pointer', '-I' + str(root / 'WhateverXe'),
        str(src), '-o', str(exe)
    ], check=True)
    run = subprocess.run([str(exe)], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, check=True)
    print(run.stdout.strip())
