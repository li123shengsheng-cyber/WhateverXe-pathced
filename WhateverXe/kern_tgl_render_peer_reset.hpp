// Gen12 shared Render reset domain (GDRST bit 1 = GEN11_GRDOM_RENDER):
// RCS (engine 0) and CCS (engine 1) share the same hardware reset bit (0x2).
// Apple's donor IGHardwareRingBuffer::resetGraphicsEngine saves/restores only
// the triggering engine's register table and calls processGPUReset() only for
// that engine, leaving the peer engine (typically CCS after an RCS reset) with
// zeroed HWS_PGA / GFX_MODE (bit3 12-entry CSB) and desynced CSB pointers.
// Preserve and re-arm the peer render-domain engine around GDRST=0x2.
#ifndef KERN_TGL_RENDER_PEER_RESET_HPP
#define KERN_TGL_RENDER_PEER_RESET_HPP

#include <stdint.h>
#include <string.h>

namespace TGLRenderPeerReset {

// Exact donor _rcsResetRegisters / _ccsResetRegisters vector layout
// (count, capacity, entries; each entry is 0x24 bytes: reg, value, masked).
struct RegTable {
	uint64_t count;
	uint64_t capacity;
	const uint8_t *entries;
};

static constexpr uint32_t EntryStride = 0x24;
static constexpr uint32_t MaxTableEntries = 36;
static constexpr uint32_t MaxSaved = 40;

struct SavedReg {
	uint32_t reg {};
	uint32_t value {};
	bool masked {};
};

struct State {
	bool active {};
	uint8_t peerEngine {255};
	uint32_t resetCtlReg {};
	uint32_t savedCount {};
	SavedReg saved[MaxSaved] {};
	bool halted {};
	bool restored {};
	bool csbReset {};
};

constexpr uint8_t peerEngineFor(uint8_t engine) {
	return engine == 0 ? 1 : (engine == 1 ? 0 : 255);
}

constexpr uint32_t resetCtlFor(uint8_t peer) {
	return peer == 1 ? 0x1A0D0U : (peer == 0 ? 0x020D0U : 0U);
}

constexpr uint32_t gfxModeFor(uint8_t peer) {
	return peer == 1 ? 0x1A29CU : (peer == 0 ? 0x0229CU : 0U);
}

inline bool hasReg(const State &s, uint32_t reg) {
	for (uint32_t i = 0; i < s.savedCount; ++i)
		if (s.saved[i].reg == reg) return true;
	return false;
}

template<class IO>
inline void appendExtraReg(State &s, uint32_t reg, bool masked, IO &io) {
	if (s.savedCount >= MaxSaved || !reg || (reg & 3U) || reg > io.barSize() - 4U || hasReg(s, reg))
		return;
	const uint32_t val = io.read(reg);
	if (val == UINT32_MAX) return;
	s.saved[s.savedCount++] = {reg, val, masked};
}

template<class IO>
inline void beforeReset(State &s, uint8_t engine, const RegTable *peerTable, IO &io) {
	s = {};
	const uint8_t peer = peerEngineFor(engine);
	if (peer > 1 || !peerTable || !peerTable->entries ||
	    peerTable->count == 0 || peerTable->count > MaxTableEntries ||
	    io.barSize() < 0x1000000ULL)
		return;

	s.peerEngine = peer;
	s.resetCtlReg = resetCtlFor(peer);
	io.wake(true);

	// Quiesce the peer render-domain engine before GDRST=0x2 fires, matching
	// IGScheduler::haltCommandStreamer (bounded to ~10 ms).
	if (s.resetCtlReg && s.resetCtlReg <= io.barSize() - 4U) {
		(void)io.read(s.resetCtlReg);
		io.write(s.resetCtlReg, 0x10001U);
		for (unsigned i = 0; i < 1000; ++i) {
			if (io.read(s.resetCtlReg) & 2U) {
				s.halted = true;
				break;
			}
			io.delayUs(10);
		}
	}

	const uint32_t count = static_cast<uint32_t>(peerTable->count);
	for (uint32_t i = 0; i < count && s.savedCount < MaxSaved; ++i) {
		const uint8_t *e = peerTable->entries + i * EntryStride;
		uint32_t reg = 0;
		memcpy(&reg, e, sizeof(reg));
		const bool masked = e[8] != 0;
		if (!reg || (reg & 3U) || reg > io.barSize() - 4U || hasReg(s, reg))
			continue;
		s.saved[s.savedCount++] = {reg, io.read(reg), masked};
	}

	// Preserve per-engine IMR/HWSTAM that donor's _ccsResetRegisters omits.
	if (peer == 1) {
		appendExtraReg(s, 0x1A0A8U, false, io); // CCS_IMR
		appendExtraReg(s, 0x1A098U, false, io); // CCS_HWSTAM
	} else {
		appendExtraReg(s, 0x02098U, false, io); // RCS_HWSTAM
	}

	io.wake(false);
	s.active = s.savedCount > 0;
}

template<class IO>
inline void afterReset(State &s, bool resetOK, bool csb12Enabled, IO &io) {
	if (!s.active || s.peerEngine > 1) return;

	io.wake(true);
	if (!resetOK) {
		// Primary reset failed; release peer halt request so peer isn't left stopped.
		if (s.resetCtlReg && s.resetCtlReg <= io.barSize() - 4U) {
			io.write(s.resetCtlReg, 0x10000U);
			(void)io.read(s.resetCtlReg);
		}
		io.wake(false);
		return;
	}

	const uint32_t modeReg = gfxModeFor(s.peerEngine);
	for (uint32_t i = 0; i < s.savedCount; ++i) {
		const auto &r = s.saved[i];
		uint32_t val = r.value;
		const uint32_t def = io.defaultResetValue(r.reg);
		if (def) val = def;
		if (csb12Enabled && r.reg == modeReg) val |= 0x8U; // Gen12 12-entry CSB
		if (r.masked) val |= 0xFFFF0000U;
		io.write(r.reg, val);
	}
	if (modeReg && modeReg <= io.barSize() - 4U)
		(void)io.read(modeReg);
	s.restored = true;

	// Re-arm the peer streamer's CSB12 pointers/HWSP and replay if active.
	s.csbReset = io.resetPeerStreamer(s.peerEngine);
	io.wake(false);
}

} // namespace TGLRenderPeerReset

#endif // KERN_TGL_RENDER_PEER_RESET_HPP
