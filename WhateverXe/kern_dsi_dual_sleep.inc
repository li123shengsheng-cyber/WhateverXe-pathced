// Display 13 Dual-Link Command-Mode VESA-DSC MIPI DSI cold sleep/wake
// and sleep power-well release (-wex-d13-sleep-wells) for Deep Idle (S0ix).
// Included only by kern_xe.cpp under #ifdef KERNEL.
#ifdef KERNEL

struct WEXDualDSIPhySnap {
	uint32_t compDw0 {}, compDw1 {}, compDw8 {}, compDw9 {}, compDw10 {};
	uint32_t clDw5 {}, clDw10 {};
	uint32_t pcsDw1Aux {}, pcsDw1Ln0 {};
	uint32_t txDw2Aux {}, txDw2Ln0 {};
	uint32_t txDw4Aux {}, txDw4Ln[4] {};
	uint32_t txDw5Aux {}, txDw5Ln0 {};
	uint32_t txDw8Ln[4] {};
	uint32_t dphyParam {}, dphyTa {}, dphyTaParam {}, dphyChkn {}, mipioDw8 {};
};

struct WEXDualDSIPortSnap {
	uint32_t chkn {}, escDiv {}, initTime {}, dphyParam {}, taParam {}, dsiTaParam {};
	uint32_t htotal {}, hsync {}, vtotal {}, vblank {}, vsync {}, vsyncShift {};
	uint32_t pwaitTo {}, hsTxTo {}, lpRxTo {}, taTo {}, dsi50 {}, calib {};
	uint32_t transFunc2 {}, transport {}, transFunc {};
	uint32_t cmdFrmCtl {}, cmdTxCtl {}, perUpd {}, perWin {}, transConf {};
};

struct WEXDualDSIDscSnap {
	uint32_t rcRange[8] {};
	uint32_t rcThresh[4] {};
	uint32_t pps[20] {};
};

struct WEXDualDSIColdSleep {
	bool bootCaptured {};
	bool dynCaptured {};
	uint32_t dsiQuiesced {};
	uint32_t wellsReleased {};
	uint32_t dsiNeedRebuild {};
	uint32_t wakeEpochBumped {};
	uint32_t sleepCycles {};
	uint32_t wakeCycles {};
	uint32_t lastSleepStage {};
	uint32_t lastWakeStage {};
	uint32_t lastError {};
	uint32_t lastReg {};
	uint32_t lastVal {};
	uint32_t seq2Pkts {};
	uint32_t wakeFrameBefore {};
	uint32_t wakeFrameAfter {};
	uint32_t sleepPW1 {}, sleepPW2 {}, sleepDDI {}, sleepDC {};
	uint32_t wakePW1 {}, wakePW2 {}, wakeDDI {}, wakeDC {};
	uint32_t savedBiosPW1Req {};
	uint32_t pll {};
	uint32_t pllCfg0 {}, pllCfg1 {}, dpclka {};
	uint32_t ddiBuf[2] {};
	uint32_t phyMisc[2] {};
	WEXDualDSIPhySnap phy[2] {};
	WEXDualDSIPortSnap port[2] {};
	uint32_t dssCtl1 {}, dssCtl2 {};
	WEXDualDSIDscSnap dsc[2] {};
	// Dynamic pipe/engine state captured at sleep entry
	uint64_t savedCdclkHz {};
	uint32_t mbusCtl {}, dispArb {}, dispArb0 {}, dispArb2 {}, pwCtl2 {}, pwDdi {}, dbufS0 {}, dbufS1 {}, dbufS2 {}, dbufS3 {};
	uint32_t ndeRst {}, dcpr2 {}, utilPin {}, pinBuf404 {}, pinBuf408 {}, pinBuf414 {};
	uint32_t chkn42070 {}, tbtHpd44030 {}, wm45264 {}, wmDbg45280 {}, wm4528c {}, rrHw45300 {};
	uint32_t chknPar1 {}, chknMisc2 {}, chknMisc3 {}, chknMisc4 {};
	uint32_t mbusAbox[3] {}, bwBuddyCtl[3] {}, bwBuddyMask[3] {};
	uint32_t southChkn1 {}, southChkn2 {}, southClkGate {};
	uint32_t ppCtl {}, ppOn {}, ppOff {}, ppDiv {}, blcCtl1 {}, blcCtl2 {};
	uint32_t pipeSrcSz {}, pipeMisc {}, pipeMisc2 {}, pipeBottom {}, pipeArb {}, pipeDbox {}, pipeGamma {}, pipeCsc {};
	uint32_t planeWm[8] {}, planeWmt {}, planeDdb {};
	uint32_t curWm[8] {}, curWmt {}, curDdb {};
	uint32_t planeCtl {}, planeStride {}, planePos {}, planeSize {}, planeSurf {}, planeAuxDist {}, planeOff {}, planeAuxOff {}, planeColor {};
	uint32_t curCtl {}, curPos {}, curBase {};
	uint32_t audFreq {};
	uint32_t ppsSent {};
	uint32_t irqRestoreStatus {};
	uint32_t cdclkStopStatus {}, cdclkSetStatus {};
	// Deferred post-wake unblank: keep OLED muted until WindowServer pushes fresh frames (no blue flash)
	thread_call_t unblankCall {};
	uint32_t pendingUnblank {};
	uint32_t unblankGen {};
	uint32_t unblankFlipStart {};
	// Priority sleep/wake notifier to exit DC9 and restore PW2/AUD_PIN_BUF/AUD_FREQ BEFORE HDEF wakes
	IONotifier *earlyWakeNotifier {};
	uint32_t earlyWakeRestores {};
};

static WEXDualDSIColdSleep wexDualSleep {};

static inline uint32_t wexMmioRd(volatile uint8_t *base, uint32_t reg) {
	return *reinterpret_cast<volatile uint32_t *>(base + reg);
}

static inline void wexMmioWr(volatile uint8_t *base, uint32_t reg, uint32_t val) {
	*reinterpret_cast<volatile uint32_t *>(base + reg) = val;
	(void)*reinterpret_cast<volatile uint32_t *>(base + reg);
}

static bool wexMmioWait(volatile uint8_t *base, uint32_t reg, uint32_t mask, uint32_t expect,
                        uint32_t timeoutUs, uint32_t stepUs = 10) {
	for(uint32_t us = 0; ; us += stepUs) {
		const uint32_t v = wexMmioRd(base, reg);
		wexDualSleep.lastReg = reg;
		wexDualSleep.lastVal = v;
		if(v == UINT32_MAX) return false;
		if((v & mask) == expect) return true;
		if(us >= timeoutUs) return false;
		if(stepUs >= 1000) IOSleep((stepUs + 999) / 1000);
		else IODelay(stepUs);
	}
}

static void wexDualDSIPublishDiag() {
	uint32_t d[25] {};
	d[0] = 1U; // schema version
	d[1] = wexD13SleepWells ? 1U : 0U;
	d[2] = wexDualSleep.bootCaptured ? 1U : 0U;
	d[3] = wexDualSleep.sleepCycles;
	d[4] = wexDualSleep.wakeCycles;
	d[5] = wexDualSleep.lastSleepStage;
	d[6] = wexDualSleep.lastWakeStage;
	d[7] = wexDualSleep.lastError;
	d[8] = wexDualSleep.lastReg;
	d[9] = wexDualSleep.lastVal;
	d[10] = wexDualSleep.seq2Pkts;
	d[11] = wexDualSleep.wakeFrameBefore;
	d[12] = wexDualSleep.wakeFrameAfter;
	d[13] = wexDualSleep.sleepPW1;
	d[14] = wexDualSleep.sleepPW2;
	d[15] = wexDualSleep.sleepDDI;
	d[16] = wexDualSleep.sleepDC;
	d[17] = wexDualSleep.wakePW1;
	d[18] = wexDualSleep.wakePW2;
	d[19] = wexDualSleep.wakeDDI;
	d[20] = wexDualSleep.wakeDC;
	d[21] = wexDualSleep.cdclkStopStatus;
	d[22] = wexDualSleep.cdclkSetStatus;
	d[23] = wexDualSleep.irqRestoreStatus;
	d[24] = wexDualSleep.earlyWakeRestores;
	IORegistryEntry::getRegistryRoot()->setProperty("WEXD13SleepWellsDiag", d, sizeof(d));
}

// Deferred post-wake unblank: wait until WindowServer submits >=2 fresh PLANE_SURF flips
// (plus 2 TE scanout frames for OLED GRAM refresh), with a hard 550 ms failsafe so the screen
// can never remain dark.
static void wexDualDSIUnblankCallback(thread_call_param_t, thread_call_param_t) {
	const uint32_t myGen = __atomic_load_n(&wexDualSleep.unblankGen, __ATOMIC_ACQUIRE);
	const uint32_t startFlips = __atomic_load_n(&wexDualSleep.unblankFlipStart, __ATOMIC_ACQUIRE);
	for(unsigned ms = 0; ms < 550U; ms += 15U) {
		if(__atomic_load_n(&wexDualSleep.pendingUnblank, __ATOMIC_ACQUIRE) == 0U ||
		   __atomic_load_n(&wexDualSleep.unblankGen, __ATOMIC_ACQUIRE) != myGen ||
		   wexDualSleep.dsiQuiesced || wexDualSleep.wellsReleased) return;
		const uint32_t flips = __atomic_load_n(&wexDSIFlipDiag[1], __ATOMIC_ACQUIRE);
		if(uint32_t(flips - startFlips) >= 2U && uint32_t(flips - startFlips) < 0x80000000U) {
			// Let 2 live 60 Hz TE frames latch the fresh WindowServer surface into OLED GRAM.
			IOSleep(35);
			break;
		}
		IOSleep(15);
	}
	if(__atomic_load_n(&wexDualSleep.pendingUnblank, __ATOMIC_ACQUIRE) == 0U ||
	   __atomic_load_n(&wexDualSleep.unblankGen, __ATOMIC_ACQUIRE) != myGen) return;
	auto &c = display13FBPower;
	if(!c.lock) {
		__atomic_store_n(&wexDualSleep.pendingUnblank, 0U, __ATOMIC_RELEASE);
		return;
	}
	IOMemoryMap *sendMap = nullptr;
	IOLockLock(c.lock);
	if(!wexDualSleep.dsiQuiesced && !wexDualSleep.wellsReleased && !wexDualSleep.dsiNeedRebuild &&
	   c.engineEnabled && !c.bridge.state.suspended && c.map &&
	   c.map->getVirtualAddress() && c.map->getLength() == 0x1000000) {
		sendMap = c.map;
		sendMap->retain();
	}
	IOLockUnlock(c.lock);
	if(sendMap) {
		const uint32_t savedLvl = __atomic_load_n(&wexDSIDCSUserLevel12, __ATOMIC_ACQUIRE);
		const uint32_t restoreLvl = (savedLvl >= 0x0040U && savedLvl <= 0x0FFFU) ? savedLvl : 0x0800U;
		dsiSendDualLinkDCS51(reinterpret_cast<volatile uint8_t *>(sendMap->getVirtualAddress()), restoreLvl, 2000);
		sendMap->release();
	}
	__atomic_store_n(&wexDualSleep.pendingUnblank, 0U, __ATOMIC_RELEASE);
}

// Capture static Dual-Link Command-Mode VESA-DSC boot configuration once while live.
static bool wexDualDSICaptureBootLocked(Display13FBPowerContext &c) {
	if(wexDualSleep.bootCaptured) return true;
	if(!c.engineEnabled || c.bridge.state.suspended || !c.map ||
	   !c.map->getVirtualAddress() || c.map->getLength() != 0x1000000) return false;
	const uint32_t pll = c.bootDSI.identity.pll;
	if(pll >= 2U) return false;
	auto base = reinterpret_cast<volatile uint8_t *>(c.map->getVirtualAddress());
	const uint32_t pw2 = wexMmioRd(base, 0x45404);
	if(pw2 == UINT32_MAX || (pw2 & 0x0C0FU) != 0x0C0FU) return false;
	if((wexMmioRd(base, 0x7B008) & 0xC0000000U) != 0xC0000000U ||
	   (wexMmioRd(base, 0x7B808) & 0xC0000000U) != 0xC0000000U) return false;

	wexDualSleep.pll = pll;
	wexDualSleep.pllCfg0 = wexMmioRd(base, 0x164284 + 8U * pll);
	wexDualSleep.pllCfg1 = wexMmioRd(base, 0x164288 + 8U * pll);
	wexDualSleep.dpclka = wexMmioRd(base, 0x164280);
	wexDualSleep.ddiBuf[0] = wexMmioRd(base, 0x64000);
	wexDualSleep.ddiBuf[1] = wexMmioRd(base, 0x64100);
	wexDualSleep.phyMisc[0] = wexMmioRd(base, 0x64C00);
	wexDualSleep.phyMisc[1] = wexMmioRd(base, 0x64C04);

	static constexpr uint32_t phyBases[2] {0x162000U, 0x6C000U};
	for(unsigned p = 0; p < 2U; ++p) {
		const uint32_t pb = phyBases[p];
		auto &s = wexDualSleep.phy[p];
		s.compDw0 = wexMmioRd(base, pb + 0x100U);
		s.compDw1 = wexMmioRd(base, pb + 0x104U);
		s.compDw8 = wexMmioRd(base, pb + 0x120U);
		s.compDw9 = wexMmioRd(base, pb + 0x124U);
		s.compDw10 = wexMmioRd(base, pb + 0x128U);
		s.clDw5 = wexMmioRd(base, pb + 0x014U);
		s.clDw10 = wexMmioRd(base, pb + 0x028U);
		s.pcsDw1Aux = wexMmioRd(base, pb + 0x304U);
		s.pcsDw1Ln0 = wexMmioRd(base, pb + 0x804U);
		s.txDw2Aux = wexMmioRd(base, pb + 0x388U);
		s.txDw2Ln0 = wexMmioRd(base, pb + 0x888U);
		s.txDw4Aux = wexMmioRd(base, pb + 0x390U);
		for(unsigned ln = 0; ln < 4U; ++ln) {
			s.txDw4Ln[ln] = wexMmioRd(base, pb + 0x890U + 0x100U * ln);
			s.txDw8Ln[ln] = wexMmioRd(base, pb + 0x8A0U + 0x100U * ln);
		}
		s.txDw5Aux = wexMmioRd(base, pb + 0x394U);
		s.txDw5Ln0 = wexMmioRd(base, pb + 0x894U);
		s.dphyParam = wexMmioRd(base, pb + 0x180U);
		s.dphyTa = wexMmioRd(base, pb + 0x184U);
		s.dphyTaParam = wexMmioRd(base, pb + 0x188U);
		s.dphyChkn = wexMmioRd(base, pb + 0x190U);
		s.mipioDw8 = wexMmioRd(base, pb + 0x1A0U);
	}

	for(unsigned d = 0; d < 2U; ++d) {
		const uint32_t db = 0x6B000U + 0x800U * d;
		auto &s = wexDualSleep.port[d];
		s.chkn = wexMmioRd(base, db + 0x094U);
		s.escDiv = wexMmioRd(base, db + 0x090U);
		s.initTime = wexMmioRd(base, db + 0x088U);
		s.dphyParam = wexMmioRd(base, db + 0x080U);
		s.taParam = wexMmioRd(base, db + 0x084U);
		s.dsiTaParam = wexMmioRd(base, db + 0x098U);
		s.htotal = wexMmioRd(base, db + 0x000U);
		s.hsync = wexMmioRd(base, db + 0x008U);
		s.vtotal = wexMmioRd(base, db + 0x00CU);
		s.vblank = wexMmioRd(base, db + 0x010U);
		s.vsync = wexMmioRd(base, db + 0x014U);
		s.vsyncShift = wexMmioRd(base, db + 0x028U);
		s.pwaitTo = wexMmioRd(base, db + 0x040U);
		s.hsTxTo = wexMmioRd(base, db + 0x044U);
		s.lpRxTo = wexMmioRd(base, db + 0x048U);
		s.taTo = wexMmioRd(base, db + 0x04CU);
		s.dsi50 = wexMmioRd(base, db + 0x050U);
		s.calib = wexMmioRd(base, db + 0x0C0U);
		s.transFunc2 = wexMmioRd(base, db + 0x404U);
		s.transport = wexMmioRd(base, db + 0x030U);
		s.transFunc = wexMmioRd(base, db + 0x400U);
		s.cmdFrmCtl = wexMmioRd(base, db + 0x034U) & ~1U;
		s.cmdTxCtl = wexMmioRd(base, db + 0x0D0U);
		s.perUpd = wexMmioRd(base, db + 0x070U);
		s.perWin = wexMmioRd(base, db + 0x074U);
		s.transConf = wexMmioRd(base, 0x7B008U + 0x800U * d);
	}

	wexDualSleep.dssCtl1 = wexMmioRd(base, 0x78000U);
	wexDualSleep.dssCtl2 = wexMmioRd(base, 0x78004U);
	for(unsigned k = 0; k < 2U; ++k) {
		const uint32_t kb = 0x78000U + 0x100U * k;
		auto &ds = wexDualSleep.dsc[k];
		for(unsigned i = 0; i < 8U; ++i) ds.rcRange[i] = wexMmioRd(base, kb + 0x008U + 4U * i);
		for(unsigned i = 0; i < 4U; ++i) ds.rcThresh[i] = wexMmioRd(base, kb + 0x054U + 4U * i);
		for(unsigned i = 0; i < 20U; ++i) ds.pps[i] = wexMmioRd(base, kb + 0x070U + 4U * i);
	}

	wexDualSleep.bootCaptured = true;
	wexDualSleep.utilPin = wexMmioRd(base, 0x48400U);
	wexDualSleep.pinBuf404 = wexMmioRd(base, 0x48404U);
	wexDualSleep.pinBuf408 = wexMmioRd(base, 0x48408U);
	wexDualSleep.pinBuf414 = wexMmioRd(base, 0x48414U);
	wexDualSleep.chkn42070 = wexMmioRd(base, 0x42070U);
	wexDualSleep.tbtHpd44030 = wexMmioRd(base, 0x44030U);
	wexDualSleep.wm45264 = wexMmioRd(base, 0x45264U);
	wexDualSleep.wmDbg45280 = wexMmioRd(base, 0x45280U);
	wexDualSleep.wm4528c = wexMmioRd(base, 0x4528CU);
	wexDualSleep.rrHw45300 = wexMmioRd(base, 0x45300U);
	wexDualSleep.ndeRst = wexMmioRd(base, 0x46408U);
	wexDualSleep.dcpr2 = wexMmioRd(base, 0x46430U);
	wexDualSleep.chknPar1 = wexMmioRd(base, 0x42080U);
	wexDualSleep.chknMisc2 = wexMmioRd(base, 0x42084U);
	wexDualSleep.chknMisc3 = wexMmioRd(base, 0x42088U);
	wexDualSleep.chknMisc4 = wexMmioRd(base, 0x4208CU);
	wexDualSleep.dispArb0 = wexMmioRd(base, 0x45000U);
	wexDualSleep.dispArb2 = wexMmioRd(base, 0x45004U);
	wexDualSleep.mbusAbox[0] = wexMmioRd(base, 0x45038U);
	wexDualSleep.mbusAbox[1] = wexMmioRd(base, 0x45048U);
	wexDualSleep.mbusAbox[2] = wexMmioRd(base, 0x4504CU);
	wexDualSleep.bwBuddyCtl[0] = wexMmioRd(base, 0x45130U);
	wexDualSleep.bwBuddyMask[0] = wexMmioRd(base, 0x45134U);
	wexDualSleep.bwBuddyCtl[1] = wexMmioRd(base, 0x45140U);
	wexDualSleep.bwBuddyMask[1] = wexMmioRd(base, 0x45144U);
	wexDualSleep.bwBuddyCtl[2] = wexMmioRd(base, 0x45150U);
	wexDualSleep.bwBuddyMask[2] = wexMmioRd(base, 0x45154U);
	wexDualSleep.southChkn1 = wexMmioRd(base, 0xC2000U);
	wexDualSleep.southChkn2 = wexMmioRd(base, 0xC2004U);
	wexDualSleep.southClkGate = wexMmioRd(base, 0xC2020U);
	wexDualSleep.ppCtl = wexMmioRd(base, 0xC7204U);
	wexDualSleep.ppOn = wexMmioRd(base, 0xC7208U);
	wexDualSleep.ppOff = wexMmioRd(base, 0xC720CU);
	wexDualSleep.ppDiv = wexMmioRd(base, 0xC7210U);
	wexDualSleep.blcCtl1 = wexMmioRd(base, 0xC8250U);
	wexDualSleep.blcCtl2 = wexMmioRd(base, 0xC8254U);
	return true;
}

static bool wexDualDSICaptureDynamicLocked(Display13FBPowerContext &c) {
	if(!wexDualDSICaptureBootLocked(c)) return false;
	auto base = reinterpret_cast<volatile uint8_t *>(c.map->getVirtualAddress());
	wexDualSleep.mbusCtl = wexMmioRd(base, 0x4438CU);
	wexDualSleep.dispArb = wexMmioRd(base, 0x45270U);
	wexDualSleep.pwCtl2 = wexMmioRd(base, 0x45404U);
	wexDualSleep.pwDdi = wexMmioRd(base, 0x45454U);
	wexDualSleep.dbufS0 = wexMmioRd(base, 0x45008U);
	wexDualSleep.dbufS1 = wexMmioRd(base, 0x44FE8U);
	wexDualSleep.dbufS2 = wexMmioRd(base, 0x44300U);
	wexDualSleep.dbufS3 = wexMmioRd(base, 0x44304U);
	wexDualSleep.pipeSrcSz = wexMmioRd(base, 0x6001CU);
	wexDualSleep.pipeMisc = wexMmioRd(base, 0x70030U);
	wexDualSleep.pipeMisc2 = wexMmioRd(base, 0x70034U);
	wexDualSleep.pipeBottom = wexMmioRd(base, 0x70038U);
	wexDualSleep.pipeArb = wexMmioRd(base, 0x70028U);
	wexDualSleep.pipeDbox = wexMmioRd(base, 0x7003CU);
	wexDualSleep.pipeGamma = wexMmioRd(base, 0x4A400U);
	wexDualSleep.pipeCsc = wexMmioRd(base, 0x49028U);
	for(unsigned i = 0; i < 8U; ++i) {
		wexDualSleep.planeWm[i] = wexMmioRd(base, 0x70240U + 4U * i);
		wexDualSleep.curWm[i] = wexMmioRd(base, 0x70140U + 4U * i);
	}
	wexDualSleep.planeWmt = wexMmioRd(base, 0x70268U);
	wexDualSleep.planeDdb = wexMmioRd(base, 0x7027CU);
	wexDualSleep.curWmt = wexMmioRd(base, 0x70168U);
	wexDualSleep.curDdb = wexMmioRd(base, 0x7017CU);
	wexDualSleep.planeCtl = wexMmioRd(base, 0x70180U);
	wexDualSleep.planeStride = wexMmioRd(base, 0x70188U);
	wexDualSleep.planePos = wexMmioRd(base, 0x7018CU);
	wexDualSleep.planeSize = wexMmioRd(base, 0x70190U);
	wexDualSleep.planeSurf = wexMmioRd(base, 0x7019CU);
	wexDualSleep.planeAuxDist = wexMmioRd(base, 0x701A0U);
	wexDualSleep.planeOff = wexMmioRd(base, 0x701A4U);
	wexDualSleep.planeAuxOff = wexMmioRd(base, 0x701A8U);
	wexDualSleep.planeColor = wexMmioRd(base, 0x701CCU);
	wexDualSleep.curCtl = wexMmioRd(base, 0x70080U);
	wexDualSleep.curPos = wexMmioRd(base, 0x70088U);
	wexDualSleep.curBase = wexMmioRd(base, 0x70084U);
	wexDualSleep.audFreq = wexMmioRd(base, 0x65900U);
	uint64_t liveHz = c.clock.nativeHz();
	if(!liveHz) {
		Display13FBClockIO clockIO{c.map};
		liveHz = Display13Clock::read(clockIO, display13ClockVariant()).nativeHz();
	}
	if(liveHz) wexDualSleep.savedCdclkHz = liveHz;
	else if(c.resumeClockHz) wexDualSleep.savedCdclkHz = c.resumeClockHz;
	wexDualSleep.dynCaptured = true;
	return true;
}

static bool wexDualDSIGpio(volatile uint8_t *base, IOSimpleLock *irqLock, unsigned role, unsigned val) {
	if(!XELP::DSI::nativePanelGPIO(role) || val > 1U || !irqLock) return false;
	const unsigned bank = role / 5U, fn = role % 5U;
	const uint32_t reg = fn == 0U ? 0xC4030U : (0xC7204U + 0x100U * bank);
	const uint32_t mask = fn == 0U ? (12U << (4U * bank)) : (fn == 1U ? 1U : 4U);
	const uint32_t bits = val ? (fn == 0U ? (4U << (4U * bank)) : (fn == 1U ? 1U : 4U)) : 0U;
	const auto saved = IOSimpleLockLockDisableInterrupt(irqLock);
	const uint32_t before = wexMmioRd(base, reg);
	bool ok = false;
	if(before != UINT32_MAX) {
		const uint32_t next = (before & ~(mask | (fn == 0U ? 0x3333U : 0U))) | bits;
		wexMmioWr(base, reg, next);
		const uint32_t after = wexMmioRd(base, reg);
		ok = (after != UINT32_MAX) && ((after & mask) == bits);
	}
	IOSimpleLockUnlockEnableInterrupt(irqLock, saved);
	return ok;
}

static bool wexDualDSIDrainPort(volatile uint8_t *base, unsigned port) {
	const uint32_t pb = 0x6B000U + 0x800U * port;
	// Wait header & payload FIFO credits full (16 headers, 64 payload dwords)
	for(unsigned us = 0; us <= 50000U; us += 50U) {
		const uint32_t st = wexMmioRd(base, pb + 0x0D0U);
		if(st == UINT32_MAX) return false;
		const uint32_t hdr = (st >> 8) & 31U, py = st & 255U;
		if(hdr >= 16U && py >= 64U) break;
		if(us == 50000U) { wexDualSleep.lastReg = pb + 0x0D0U; wexDualSleep.lastVal = st; return false; }
		IODelay(50);
	}
	// Wait LP TX busy bit 17 clear
	for(unsigned us = 0; us <= 10000U; us += 20U) {
		const uint32_t lp = wexMmioRd(base, pb + 0x0D8U);
		if(lp == UINT32_MAX) return false;
		if(!(lp & (1U << 17))) { IODelay(20); return true; }
		if(us == 10000U) { wexDualSleep.lastReg = pb + 0x0D8U; wexDualSleep.lastVal = lp; return false; }
		IODelay(20);
	}
	return true;
}

enum class WEXSeqPart : uint8_t { All = 0, ResetOnly = 1, AfterReset = 2 };

static bool wexDualDSISeqHasLeadingReset(const XELP::DSI::Sequences &seqs, unsigned seqId) {
	if(!seqs.valid() || seqId == 0U || seqId >= 12U) return false;
	const auto bytes = seqs.sequence[seqId];
	if(XELP::DSI::absentSequence(bytes)) return false;
	for(size_t at = 0; at < bytes.size; ) {
		const uint8_t op = bytes.data[at++];
		if(!op) return false;
		if(at >= bytes.size) return false;
		const size_t n = bytes.data[at++];
		if(n > bytes.size - at) return false;
		if(op == 3U) return true;
		if(op != 2U) return false;
		at += n;
	}
	return false;
}

static bool wexDualDSIRunVBTSeq(volatile uint8_t *base, IOSimpleLock *irqLock,
                                const XELP::DSI::Sequences &seqs, unsigned seqId,
                                uint32_t *pktsOut = nullptr,
                                WEXSeqPart part = WEXSeqPart::All,
                                bool muteBacklight = false) {
	if(!seqs.valid() || seqId == 0U || seqId >= 12U) return false;
	const auto bytes = seqs.sequence[seqId];
	if(XELP::DSI::absentSequence(bytes)) return true;
	const bool canSplit = (part != WEXSeqPart::All) && wexDualDSISeqHasLeadingReset(seqs, seqId);
	if(part == WEXSeqPart::ResetOnly && !canSplit) return true;
	bool inResetBlock = true;
	bool dirty[2] {false, false};
	auto drainBoth = [&]() -> bool {
		for(unsigned p = 0; p < 2U; ++p) {
			if(dirty[p]) {
				if(!wexDualDSIDrainPort(base, p)) return false;
				dirty[p] = false;
			}
		}
		return true;
	};
	for(size_t at = 0; at < bytes.size; ) {
		const uint8_t op = bytes.data[at++];
		if(!op) return drainBoth();
		if(at >= bytes.size) return false;
		const size_t n = bytes.data[at++];
		if(n > bytes.size - at) return false;
		const uint8_t *p = bytes.data + at;
		at += n;
		if(inResetBlock && op != 2U && op != 3U) inResetBlock = false;
		if(canSplit) {
			if(part == WEXSeqPart::ResetOnly && !inResetBlock) return drainBoth();
			if(part == WEXSeqPart::AfterReset && inResetBlock) continue;
		}
		if(op == 1U) {
			if(n < 4U) return false;
			const unsigned port = (p[0] & 0x08U) ? 1U : 0U;
			const uint8_t dt = p[1];
			const size_t len = uint32_t(p[2]) | (uint32_t(p[3]) << 8);
			if(len != n - 4U) return false;
			static constexpr uint8_t mutedDcs51[3] {0x51U, 0x00U, 0x00U};
			const bool mutePkt = muteBacklight && dt == 0x39U && len == 3U && p[4] == 0x51U;
			const auto pkt = XELP::DSI::packet(dt, mutePkt ? XELP::DSI::Span{mutedDcs51, 3U} : XELP::DSI::Span{p + 4, len});
			if(!pkt.valid) return false;
			const uint32_t pb = 0x6B000U + 0x800U * port;
			const uint32_t words = static_cast<uint32_t>((pkt.payload.size + 3U) / 4U);
			for(unsigned us = 0; ; us += 50U) {
				const uint32_t st = wexMmioRd(base, pb + 0x0D0U);
				if(st == UINT32_MAX) return false;
				const uint32_t hdr = (st >> 8) & 31U, py = st & 255U;
				if(hdr >= 1U && py >= words) break;
				if(us >= 50000U) { wexDualSleep.lastReg = pb + 0x0D0U; wexDualSleep.lastVal = st; return false; }
				IODelay(50);
			}
			for(size_t off = 0; off < pkt.payload.size; off += 4U) {
				uint32_t w = 0;
				for(unsigned i = 0; i < 4U && off + i < pkt.payload.size; ++i)
					w |= uint32_t(pkt.payload.data[off + i]) << (8U * i);
				*reinterpret_cast<volatile uint32_t *>(base + pb + 0x104U) = w;
			}
			*reinterpret_cast<volatile uint32_t *>(base + pb + 0x100U) = pkt.header;
			dirty[port] = true;
			if(pktsOut) ++(*pktsOut);
		} else if(op == 2U) {
			if(n != 4U || !drainBoth()) return false;
			const uint32_t us = XELP::DSI::sequenceU32(p);
			if(us >= 1000U) IOSleep((us + 999U) / 1000U);
			else if(us) IODelay(us);
		} else if(op == 3U) {
			if(n != 3U || !drainBoth()) return false;
			if(!wexDualDSIGpio(base, irqLock, p[1], p[2])) return false;
		} else {
			return false;
		}
	}
	return false;
}

// Sleep Phase 1: Quiesce Dual-Link Command-Mode VESA-DSC OLED + DSI0/1 + DDI A/B + DPLL + Panel Power.
// Caller must NOT hold c.lock or fb+0x4220 mutex (holds retained map reference).
static bool wexDualDSIQuiesceForSleep(IOMemoryMap *map, const XELP::DSI::Profile &profile) {
	if(!map || !map->getVirtualAddress() || map->getLength() != 0x1000000 || !wexDualSleep.dynCaptured) return false;
	__atomic_store_n(&wexDualSleep.pendingUnblank, 0U, __ATOMIC_RELEASE);
	__atomic_fetch_add(&wexDualSleep.unblankGen, 1U, __ATOMIC_ACQ_REL);
	if(wexDualSleep.unblankCall) thread_call_cancel(wexDualSleep.unblankCall);
	auto base = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
	auto irqLock = display13FBIRQ.lock;
	wexDualSleep.lastSleepStage = 1;
	wexDualSleep.lastError = 0;

	// S1: Stop Cursor A & Plane 1 A
	if(wexDualSleep.curCtl & 63U) {
		wexMmioWr(base, 0x70080U, wexDualSleep.curCtl & ~63U);
		wexMmioWr(base, 0x70084U, wexDualSleep.curBase);
	}
	if(wexDualSleep.planeCtl & (1U << 31)) {
		wexMmioWr(base, 0x70180U, wexDualSleep.planeCtl & ~(1U << 31));
		wexMmioWr(base, 0x7019CU, wexDualSleep.planeSurf);
		const uint32_t f0 = wexMmioRd(base, 0x70040U);
		for(unsigned ms = 0; ms < 40U; ++ms) {
			if(wexMmioRd(base, 0x70040U) != f0) break;
			IOSleep(1);
		}
	}
	wexDualSleep.lastSleepStage = 2;

	// S2: Stop periodic Command-Mode updates on BOTH DSI0 & DSI1
	for(unsigned d = 0; d < 2U; ++d) {
		const uint32_t frmReg = 0x6B034U + 0x800U * d;
		const uint32_t frm = wexMmioRd(base, frmReg);
		if(frm != UINT32_MAX && (frm & (1U << 29))) {
			wexMmioWr(base, frmReg, frm & ~(1U << 29));
		}
	}
	IOSleep(20);
	wexDualSleep.lastSleepStage = 3;

	// S3: Disable DSI0 & DSI1 Transcoders + VESA DSC
	wexMmioWr(base, 0x7B008U, wexMmioRd(base, 0x7B008U) & ~(1U << 31));
	wexMmioWr(base, 0x7B808U, wexMmioRd(base, 0x7B808U) & ~(1U << 31));
	if(!wexMmioWait(base, 0x7B008U, 0xC0000000U, 0U, 50000U, 1000U) ||
	   !wexMmioWait(base, 0x7B808U, 0xC0000000U, 0U, 50000U, 1000U)) {
		wexDualSleep.lastError = 3; return false;
	}
	wexMmioWr(base, 0x78004U, 0U);
	wexMmioWr(base, 0x78000U, 0U);
	wexDualSleep.lastSleepStage = 4;

	// S4: VBT Seq 4 (DISPLAY_OFF: DCS 0x28 + 0x10 + 230ms on DSI0 & DSI1)
	if(!wexDualDSIRunVBTSeq(base, irqLock, profile.sequences, 4U)) {
		wexDualSleep.lastError = 4; return false;
	}
	wexDualSleep.lastSleepStage = 5;

	// S5: Enter ULPS on DSI0 & DSI1
	for(unsigned d = 0; d < 2U; ++d) {
		const uint32_t lpReg = 0x6B0D8U + 0x800U * d;
		const uint32_t lp = wexMmioRd(base, lpReg);
		if(lp != UINT32_MAX) {
			wexMmioWr(base, lpReg, (lp & ~(1U << 8)) | 1U);
			(void)wexMmioWait(base, lpReg, 1U << 16, 1U << 16, 10000U, 10U);
		}
	}
	wexDualSleep.lastSleepStage = 6;

	// S6: Disable DSI0/1 Function, DDI A/B Buffers, and gate DDI A/B clocks
	wexMmioWr(base, 0x6B400U, wexMmioRd(base, 0x6B400U) & ~(1U << 31));
	wexMmioWr(base, 0x6BC00U, wexMmioRd(base, 0x6BC00U) & ~(1U << 31));
	wexMmioWr(base, 0x164280U, wexMmioRd(base, 0x164280U) & ~0x0C00U);
	wexMmioWr(base, 0x64000U, wexMmioRd(base, 0x64000U) & ~(1U << 31));
	wexMmioWr(base, 0x64100U, wexMmioRd(base, 0x64100U) & ~(1U << 31));
	(void)wexMmioWait(base, 0x64000U, 0x80000080U, 0x80U, 1000U, 10U);
	(void)wexMmioWait(base, 0x64100U, 0x80000080U, 0x80U, 1000U, 10U);
	wexMmioWr(base, 0x164280U, wexMmioRd(base, 0x164280U) | 0x0C00U);
	wexDualSleep.lastSleepStage = 7;

	// S7: Clear MIPI mode select on DSI0/1 & disable DPLL
	wexMmioWr(base, 0x6B094U, wexMmioRd(base, 0x6B094U) & ~1U);
	wexMmioWr(base, 0x6B894U, wexMmioRd(base, 0x6B894U) & ~1U);
	const uint32_t pllReg = 0x46010U + 4U * wexDualSleep.pll;
	wexMmioWr(base, pllReg, wexMmioRd(base, pllReg) & ~(1U << 31));
	(void)wexMmioWait(base, pllReg, 0xC0000000U, 0U, 2000U, 10U);
	wexMmioWr(base, pllReg, wexMmioRd(base, pllReg) & ~(1U << 27));
	(void)wexMmioWait(base, pllReg, 0xCC000000U, 0U, 2000U, 10U);
	wexDualSleep.lastSleepStage = 8;

	// S8: VBT Seq 5 (ASSERT_RESET) + ppsUs[3] + Seq 11 (POWER_OFF)
	if(!wexDualDSIRunVBTSeq(base, irqLock, profile.sequences, 5U)) {
		wexDualSleep.lastError = 5; return false;
	}
	if(profile.ppsUs[3] >= 1000U) IOSleep((profile.ppsUs[3] + 999U) / 1000U);
	if(!wexDualDSIRunVBTSeq(base, irqLock, profile.sequences, 11U)) {
		wexDualSleep.lastError = 11; return false;
	}
	wexDualSleep.lastSleepStage = 9;
	wexDualSleep.dsiQuiesced = 1U;
	wexDualSleep.wakeEpochBumped = 0U;
	++wexDualSleep.sleepCycles;
	return true;
}

// Sleep Phase 2: Release ALL Display Power Wells (DBUF -> CDCLK -> DDI/AUX/PW2 -> DC9).
// Runs in wrapAlderLakeNPowerOverride(false) after all 3 framebuffers are down.
static void wexDualDSIReleaseWellsForSleep(Display13FBPowerContext &c) {
	if(!wexD13SleepWells || !wexDualSleep.dsiQuiesced || wexDualSleep.wellsReleased) return;
	if(!c.map || !c.map->getVirtualAddress() || c.map->getLength() != 0x1000000) return;
	auto base = reinterpret_cast<volatile uint8_t *>(c.map->getVirtualAddress());
	auto &irq = display13FBIRQ;

	// S10: Mask ALL Display IRQs (North + South) so PCH cannot spam wakes during S0ix
	if(irq.lock && irq.base) {
		Display13FBIRQIO irqIO{irq.base};
		const auto saved = IOSimpleLockLockDisableInterrupt(irq.lock);
		irqIO.write(Display13FBIRQ::Master, 0U);
		(void)irqIO.read(Display13FBIRQ::Master);
		wexMmioWr(base, 0x44404U, 0xFFFFFFFFU);
		wexMmioWr(base, 0x44414U, 0xFFFFFFFFU);
		wexMmioWr(base, 0x44424U, 0xFFFFFFFFU);
		wexMmioWr(base, 0x44444U, 0xFFFFFFFFU);
		wexMmioWr(base, 0x44464U, 0xFFFFFFFFU);
		wexMmioWr(base, 0xC4004U, 0xFFFFFFFFU);
		const uint32_t sdeIir = wexMmioRd(base, 0xC4008U);
		if(sdeIir && sdeIir != UINT32_MAX) wexMmioWr(base, 0xC4008U, sdeIir);
		irq.state.enabled = false;
		irq.powerLost = true;
		irq.rearmPending = true;
		wexDSISleepState.irqMasked = 1U;
		IOSimpleLockUnlockEnableInterrupt(irq.lock, saved);
	}
	wexDualSleep.lastSleepStage = 10;

	// S11: Disable ALL 4 ADL-P DBUF slices (S0=0x45008, S1=0x44FE8, S2=0x44300, S3=0x44304)
	static constexpr uint32_t dbufRegs[4] {0x45008U, 0x44FE8U, 0x44300U, 0x44304U};
	for(uint32_t reg : dbufRegs) {
		const uint32_t v = wexMmioRd(base, reg);
		if(v != UINT32_MAX && (v & (1U << 31))) {
			wexMmioWr(base, reg, v & ~(1U << 31));
			(void)wexMmioWait(base, reg, 1U << 30, 0U, 1000U, 10U);
		}
	}
	wexDualSleep.lastSleepStage = 11;

	// S12: Stop CDCLK PLL & lower PCODE voltage
	{
		Display13FBClockIO clockIO{c.map};
		const auto ch = Display13Clock::stop(clockIO, {true, false, 0U}, display13ClockVariant());
		wexDualSleep.cdclkStopStatus = static_cast<uint32_t>(ch.status);
		if(ch.status == Display13Clock::ChangeStatus::Complete) {
			c.clock = ch.after;
			c.clockStopped = true;
		}
	}
	wexDualSleep.lastSleepStage = 12;

	// S13: Uninit Combo PHY A/B comp power-down (ICL_PHY_MISC bit 23 = 1),
	// then clear PWR_WELL_CTL_AUX, PWR_WELL_CTL_DDI, and PWR_WELL_CTL2 in reverse dependency order
	// (PW_A/B/C -> PW2 -> PW1), plus any BIOS requests in CTL1.
	wexMmioWr(base, 0x64C00U, wexMmioRd(base, 0x64C00U) | (1U << 23));
	wexMmioWr(base, 0x64C04U, wexMmioRd(base, 0x64C04U) | (1U << 23));
	wexMmioWr(base, 0x45444U, 0U);
	wexMmioWr(base, 0x45454U, 0U);
	(void)wexMmioWait(base, 0x45454U, 0x5555U, 0U, 5000U, 10U);
	wexMmioWr(base, 0x45404U, wexMmioRd(base, 0x45404U) & 0x000AU);
	(void)wexMmioWait(base, 0x45404U, 0x5550U, 0U, 5000U, 10U);
	wexMmioWr(base, 0x45404U, wexMmioRd(base, 0x45404U) & 0x0002U);
	(void)wexMmioWait(base, 0x45404U, 0x0004U, 0U, 5000U, 10U);
	wexMmioWr(base, 0x45404U, 0U);
	const uint32_t pw1 = wexMmioRd(base, 0x45400U);
	wexDualSleep.savedBiosPW1Req = (pw1 != UINT32_MAX) ? (pw1 & 0xAAAAU) : 0U;
	if(wexDualSleep.savedBiosPW1Req) {
		wexMmioWr(base, 0x45400U, pw1 & ~0xAAAAU);
	}
	(void)wexMmioWait(base, 0x45404U, 0x5555U, 0U, 10000U, 20U);
	wexDualSleep.lastSleepStage = 13;

	// S14: Enable DC9 (bit 3 of DC_STATE_EN = 0x45504)
	wexMmioWr(base, 0x45504U, 0x00000008U);
	wexDualSleep.sleepPW1 = wexMmioRd(base, 0x45400U);
	wexDualSleep.sleepPW2 = wexMmioRd(base, 0x45404U);
	wexDualSleep.sleepDDI = wexMmioRd(base, 0x45454U);
	wexDualSleep.sleepDC = wexMmioRd(base, 0x45504U);
	wexDualSleep.lastSleepStage = 14;
	wexDualSleep.wellsReleased = 1U;
	wexDualSleep.dsiNeedRebuild = 1U;
	wexDualSleep.wakeEpochBumped = 0U;
	// Pipe A (bit 0) DDB/WM is restored directly by our W16/W17 before scanout resumes;
	// only mark external peer pipes (Pipe B/C: bits 1..2) as restorePending so
	// Display13DBUF::restoreAllocation() never hits Status::Conflict (c.dbuf.faulted=true) on live Pipe A!
	c.dbuf.restorePending |= (c.dbuf.selected & ~1U);
	for(unsigned tc = 0; tc < 4U; ++tc) {
		c.tcMode[tc].notePowerLoss();
		c.tcSignalReady[tc] = false;
		c.tcDPLink[tc] = {};
	}
	wexDualDSIPublishDiag();
}

// Check hardware transcoders (Pipe A..D) — as soon as DSI is quiesced and ZERO CPU transcoders
// are active (no external display scanning out), release ALL display power wells + enter DC9 (S10..S14).
static void wexDualDSITryReleaseWellsAfterFBOFF(IOService *fb) {
	if(!wexD13SleepWells || !wexDualSleep.dsiQuiesced || wexDualSleep.wellsReleased || !fb) return;
	auto &c = display13FBPower;
	if(!c.lock) return;
	IOLockLock(c.lock);
	if(c.map && c.map->getVirtualAddress() && c.map->getLength() == 0x1000000) {
		auto base = reinterpret_cast<volatile uint8_t *>(c.map->getVirtualAddress());
		bool anyPipeActive = false;
		static constexpr uint32_t transConfs[6] {0x70008U, 0x71008U, 0x72008U, 0x73008U, 0x7B008U, 0x7B808U};
		for(uint32_t reg : transConfs) {
			const uint32_t v = wexMmioRd(base, reg);
			if(v == UINT32_MAX || (v & 0xC0000000U) != 0U) {
				anyPipeActive = true;
				break;
			}
		}
		if(!anyPipeActive) wexDualDSIReleaseWellsForSleep(c);
	}
	IOLockUnlock(c.lock);
}

// Wake Phase 1: Exit DC9 and restore shared Display 13 Power Wells, CDCLK, MBUS, DBUF, GGTT, Audio.
// Caller holds c.lock.
static bool wexDualDSIRestoreWellsLocked(Display13FBPowerContext &c) {
	if(!wexDualSleep.wellsReleased) return true;
	if(!c.map || !c.map->getVirtualAddress() || c.map->getLength() != 0x1000000) return false;
	auto base = reinterpret_cast<volatile uint8_t *>(c.map->getVirtualAddress());
	if(wexMmioRd(base, 0x42000U) == UINT32_MAX) return false;
	wexDualSleep.lastWakeStage = 1;
	wexDualSleep.lastError = 0;

	// W1: Exit DC9 & restore PCH reset handshake (icl_display_core_init)
	wexMmioWr(base, 0x45504U, 0U);
	if(wexDualSleep.ndeRst != UINT32_MAX) wexMmioWr(base, 0x46408U, wexDualSleep.ndeRst);
	wexDualSleep.lastWakeStage = 2;

	// W2: Wait PG0 fuse, then initialize Combo PHY A & B BEFORE PW1 (icl_display_core_init + intel_combo_phy.c!)
	if(!wexMmioWait(base, 0x42000U, 1U << 27, 1U << 27, 5000U, 10U)) {
		wexDualSleep.lastError = 102; return false;
	}
	{
		static constexpr uint32_t phyBases[2] {0x162000U, 0x6C000U};
		static constexpr uint32_t phyMiscRegs[2] {0x64C00U, 0x64C04U};
		for(unsigned p = 0; p < 2U; ++p) {
			const uint32_t pb = phyBases[p];
			const auto &s = wexDualSleep.phy[p];
			wexMmioWr(base, phyMiscRegs[p], wexDualSleep.phyMisc[p] & ~(1U << 23));
			// intel_combo_phy.c: TX_DW8_GRP ODCC + PCS_DW1_GRP RUN_DCC_ONCE BEFORE procmon/COMP_INIT!
			wexMmioWr(base, pb + 0x6A0U, (wexMmioRd(base, pb + 0x8A0U) & ~(7U << 29)) | (s.txDw8Ln[0] & (7U << 29)));
			wexMmioWr(base, pb + 0x604U, (wexMmioRd(base, pb + 0x804U) & ~(3U << 20)) | (1U << 20));
			wexMmioWr(base, pb + 0x104U, (wexMmioRd(base, pb + 0x104U) & ~0x00FF00FFU) | (s.compDw1 & 0x00FF00FFU));
			wexMmioWr(base, pb + 0x124U, s.compDw9);
			wexMmioWr(base, pb + 0x128U, s.compDw10);
			if(s.compDw8 & (1U << 24))
				wexMmioWr(base, pb + 0x120U, wexMmioRd(base, pb + 0x120U) | (1U << 24));
			if(s.compDw0 & (1U << 31))
				wexMmioWr(base, pb + 0x100U, wexMmioRd(base, pb + 0x100U) | (1U << 31));
			wexMmioWr(base, pb + 0x014U, (wexMmioRd(base, pb + 0x014U) & ~(1U << 4)) | (s.clDw5 & (1U << 4)));
		}
	}
	wexDualSleep.lastWakeStage = 3;

	// W3: Restore PWR_WELL_CTL2 in hardware dependency order (PW1 -> PW2 -> PW_A/B/C),
	// ensuring every held non-TC domain in c.bridge.state is powered ON, plus DDI A/B IO power.
	uint32_t targetReq = (wexDualSleep.pwCtl2 ? wexDualSleep.pwCtl2 : 0x0000FC0FU) & 0xAAAAU;
	for(unsigned d = 0; d < 5U; ++d) {
		if(c.bridge.state.refs[d]) targetReq |= Display13Power::request(d);
	}
	if(targetReq & ~0x000AU) targetReq |= 0x000AU;
	else if(targetReq) targetReq |= 0x0002U;
	uint32_t curReq = 0;
	if(targetReq & (1U << 1)) {
		curReq |= (1U << 1);
		wexMmioWr(base, 0x45404U, curReq);
		if(!wexMmioWait(base, 0x45404U, 1U << 0, 1U << 0, 5000U, 10U) ||
		   !wexMmioWait(base, 0x42000U, 1U << 26, 1U << 26, 5000U, 10U)) {
			wexDualSleep.lastError = 103; return false;
		}
	}
	if(targetReq & (1U << 3)) {
		curReq |= (1U << 3);
		wexMmioWr(base, 0x45404U, curReq);
		if(!wexMmioWait(base, 0x45404U, 1U << 2, 1U << 2, 5000U, 10U) ||
		   !wexMmioWait(base, 0x42000U, 1U << 25, 1U << 25, 5000U, 10U)) {
			wexDualSleep.lastError = 104; return false;
		}
	}
	const uint32_t pipeReq = targetReq & ~0x000AU;
	if(pipeReq) {
		curReq |= pipeReq;
		wexMmioWr(base, 0x45404U, curReq);
		const uint32_t pipeState = pipeReq >> 1;
		if(!wexMmioWait(base, 0x45404U, pipeState, pipeState, 5000U, 10U)) {
			wexDualSleep.lastError = 105; return false;
		}
		for(unsigned p = 0; p < 3U; ++p) {
			if(pipeReq & (1U << (11U + 2U * p))) {
				const uint32_t fuseBit = 1U << (21U - p);
				if(!wexMmioWait(base, 0x42000U, fuseBit, fuseBit, 5000U, 10U)) {
					wexDualSleep.lastError = 106; return false;
				}
			}
		}
	}
	// Sync Display13Power::State identically to Display13Power::restore(deferTC=true):
	// mark all held TC DDI/AUX domains as deferredTC so external Type-C monitors cleanly
	// re-acquire AUX/DDI after TC PHY mode handshake without hitting Status::RequestLost!
	// Leave DDI A/B IO power (0x45454) to W8 (AFTER CDCLK + Seq 10 POWER_ON + 0x6B094).
	{
		auto &bs = c.bridge.state;
		for(unsigned d = 0; d < Display13Power::Count; ++d) {
			const uint32_t mask = 1U << d;
			if(Display13Power::tcDDI(d) || Display13Power::tcAux(d)) {
				bs.owned &= ~mask;
				bs.borrowed &= ~mask;
				if(bs.refs[d]) bs.deferredTC |= mask;
				else bs.deferredTC &= ~mask;
			} else if(d < 5U && bs.refs[d]) {
				bs.owned |= mask;
				bs.borrowed &= ~mask;
			}
		}
		bs.suspended = false;
		if(c.power && c.controller) {
			(void)Display13Power::publishObject(c.bridge, c.power, 0x80, c.controller, 0x1C20);
		}
	}
	wexDualSleep.lastWakeStage = 4;

	// W4: Restore CDCLK via Display13Clock::set
	const uint64_t wantHz = wexDualSleep.savedCdclkHz ? wexDualSleep.savedCdclkHz : c.clock.nativeHz();
	if(wantHz) {
		Display13FBClockIO clockIO{c.map};
		const auto ch = Display13Clock::set(clockIO, wantHz, {true, true, 0U}, display13ClockVariant());
		wexDualSleep.cdclkSetStatus = static_cast<uint32_t>(ch.status);
		if(ch.status != Display13Clock::ChangeStatus::Complete) {
			wexDualSleep.lastError = 107; return false;
		}
		c.clock = ch.after;
		c.clockStopped = false;
	}
	wexDualSleep.lastWakeStage = 5;

	// W5: Restore NDE core regs (ALL 4 DBUF slices S0..S3, MBUS, BW_BUDDY, ARB, CHICKEN, UTIL/PIN_BUF, GGTT, Audio)
	if(wexDualSleep.mbusCtl && wexDualSleep.mbusCtl != UINT32_MAX)
		wexMmioWr(base, 0x4438CU, wexDualSleep.mbusCtl);
	{
		const uint32_t dbufAddrs[4] {0x45008U, 0x44FE8U, 0x44300U, 0x44304U};
		const uint32_t dbufVals[4] {wexDualSleep.dbufS0, wexDualSleep.dbufS1, wexDualSleep.dbufS2, wexDualSleep.dbufS3};
		for(unsigned s = 0; s < 4U; ++s) {
			if(dbufVals[s] != UINT32_MAX && (dbufVals[s] & (1U << 31))) {
				wexMmioWr(base, dbufAddrs[s], dbufVals[s]);
				(void)wexMmioWait(base, dbufAddrs[s], 1U << 30, 1U << 30, 2000U, 10U);
			}
		}
	}
	if(wexDualSleep.chkn42070 != UINT32_MAX) wexMmioWr(base, 0x42070U, wexDualSleep.chkn42070);
	if(wexDualSleep.tbtHpd44030 != UINT32_MAX) wexMmioWr(base, 0x44030U, wexDualSleep.tbtHpd44030);
	if(wexDualSleep.wm45264 != UINT32_MAX) wexMmioWr(base, 0x45264U, wexDualSleep.wm45264);
	if(wexDualSleep.wmDbg45280 != UINT32_MAX) wexMmioWr(base, 0x45280U, wexDualSleep.wmDbg45280);
	if(wexDualSleep.wm4528c != UINT32_MAX) wexMmioWr(base, 0x4528CU, wexDualSleep.wm4528c);
	if(wexDualSleep.rrHw45300 != UINT32_MAX) wexMmioWr(base, 0x45300U, wexDualSleep.rrHw45300);
	if(wexDualSleep.dispArb0 != UINT32_MAX) wexMmioWr(base, 0x45000U, wexDualSleep.dispArb0);
	if(wexDualSleep.dispArb2 != UINT32_MAX) wexMmioWr(base, 0x45004U, wexDualSleep.dispArb2);
	if(wexDualSleep.mbusAbox[0] != UINT32_MAX) wexMmioWr(base, 0x45038U, wexDualSleep.mbusAbox[0]);
	if(wexDualSleep.mbusAbox[1] != UINT32_MAX) wexMmioWr(base, 0x45048U, wexDualSleep.mbusAbox[1]);
	if(wexDualSleep.mbusAbox[2] != UINT32_MAX) wexMmioWr(base, 0x4504CU, wexDualSleep.mbusAbox[2]);
	for(unsigned b = 0; b < 3U; ++b) {
		if(wexDualSleep.bwBuddyMask[b] != UINT32_MAX) wexMmioWr(base, 0x45134U + 0x10U * b, wexDualSleep.bwBuddyMask[b]);
		if(wexDualSleep.bwBuddyCtl[b] != UINT32_MAX) wexMmioWr(base, 0x45130U + 0x10U * b, wexDualSleep.bwBuddyCtl[b]);
	}
	if(wexDualSleep.chknPar1 != UINT32_MAX) wexMmioWr(base, 0x42080U, wexDualSleep.chknPar1);
	if(wexDualSleep.chknMisc2 != UINT32_MAX) wexMmioWr(base, 0x42084U, wexDualSleep.chknMisc2 | (1U << 30));
	else {
		const uint32_t dpt = wexMmioRd(base, 0x42084U);
		if(dpt != UINT32_MAX) wexMmioWr(base, 0x42084U, dpt | (1U << 30));
	}
	if(wexDualSleep.chknMisc3 != UINT32_MAX) wexMmioWr(base, 0x42088U, wexDualSleep.chknMisc3);
	if(wexDualSleep.chknMisc4 != UINT32_MAX) wexMmioWr(base, 0x4208CU, wexDualSleep.chknMisc4);
	if(wexDualSleep.dcpr2 != UINT32_MAX) wexMmioWr(base, 0x46430U, wexDualSleep.dcpr2);
	if(wexDualSleep.utilPin != UINT32_MAX) wexMmioWr(base, 0x48400U, wexDualSleep.utilPin);
	if(wexDualSleep.pinBuf404 != UINT32_MAX) wexMmioWr(base, 0x48404U, wexDualSleep.pinBuf404);
	if(wexDualSleep.pinBuf408 != UINT32_MAX) wexMmioWr(base, 0x48408U, wexDualSleep.pinBuf408);
	if(wexDualSleep.pinBuf414 != UINT32_MAX) wexMmioWr(base, 0x48414U, wexDualSleep.pinBuf414);
	if(wexDualSleep.southChkn1 != UINT32_MAX) wexMmioWr(base, 0xC2000U, wexDualSleep.southChkn1);
	if(wexDualSleep.southChkn2 != UINT32_MAX) wexMmioWr(base, 0xC2004U, wexDualSleep.southChkn2);
	if(wexDualSleep.southClkGate != UINT32_MAX) wexMmioWr(base, 0xC2020U, wexDualSleep.southClkGate);
	// Restore PCH Panel Power Sequencer & PWM (kern_dsi_sleep_image.hpp: 0xC7204 bit 1 PANEL_RESET is cleared by S0i2.0!)
	const uint32_t ppBefore = wexMmioRd(base, 0xC7204U);
	if(wexDualSleep.ppOn != UINT32_MAX) wexMmioWr(base, 0xC7208U, wexDualSleep.ppOn);
	if(wexDualSleep.ppOff != UINT32_MAX) wexMmioWr(base, 0xC720CU, wexDualSleep.ppOff);
	if(wexDualSleep.ppDiv != UINT32_MAX) wexMmioWr(base, 0xC7210U, wexDualSleep.ppDiv);
	if(wexDualSleep.blcCtl2 != UINT32_MAX) wexMmioWr(base, 0xC8254U, wexDualSleep.blcCtl2);
	if(wexDualSleep.blcCtl1 != UINT32_MAX) wexMmioWr(base, 0xC8250U, wexDualSleep.blcCtl1);
	if(wexDualSleep.ppCtl != UINT32_MAX && ppBefore != UINT32_MAX) {
		wexMmioWr(base, 0xC7204U, (ppBefore & ~2U) | (wexDualSleep.ppCtl & 2U));
	}
	if(wexDualSleep.dispArb && wexDualSleep.dispArb != UINT32_MAX)
		wexMmioWr(base, 0x45270U, wexDualSleep.dispArb);
	if(wexDualSleep.audFreq && wexDualSleep.audFreq != UINT32_MAX) {
		display13AudioSaveFreqLocked(wexDualSleep.audFreq);
		(void)display13AudioRestoreFreqLocked(c.map);
	}
	{
		Display13FBSSTIO audIO{c.map};
		uint32_t pb = 0, pa = 0, wb = 0, wa = 0; bool en = false;
		(void)Display13Audio::ensureAudPinBuf(audIO, pb, pa, en);
		(void)Display13Audio::pulseCodecWake(audIO, wb, wa);
	}
	// Leave Display13FBIRQ armed by the first pipe to turn on (W18 for internal DSI Pipe A,
	// or native enablePipe for external Type-C Pipe B) and extended by the second pipe via
	// extendActivePipes(), matching upstream deferRearm() semantics.
	if(!wexDualSleep.wakeEpochBumped) {
		++c.restoreEpoch;
		wexDualSleep.wakeEpochBumped = 1U;
	}
	c.restorePending = false;
	c.engineEnabled = true;
	c.clockStopped = false;
	wexDualSleep.wakePW1 = wexMmioRd(base, 0x45400U);
	wexDualSleep.wakePW2 = wexMmioRd(base, 0x45404U);
	wexDualSleep.wakeDC = wexMmioRd(base, 0x45504U);
	wexDualSleep.wellsReleased = 0U;
	wexDualSleep.lastWakeStage = 6;
	return true;
}

// Priority sleep/wake callback: fires on kIOMessageSystemCapabilityChange (0 -> non-zero,
// covering BOTH DarkWake 0->9 and Full Wake 0->0xF) and kIOMessageSystemWillPowerOn, AFTER
// IOPCIFamily has restored IGPU to PCI D0 and BEFORE HDEF::setDevicePowerState(0->2) wakes
// AppleHDAController. Exits DC9 and restores PW1/PW2/CDCLK/AUDIO_PIN_BUF_CTL/AUD_FREQ_CNTRL/
// CodecWake (~5 ms, leaving OLED off) so the iDisp codec (addr=2) responds immediately to
// CORB verbs without 1.0 s timeouts tearing down AppleHDAHDMI_DPDriver.
static IOReturn wexDualDSISleepWakeHandler(void *, void *, UInt32 messageType,
                                           IOService *, void *messageArgument, vm_size_t) {
	if(!wexD13SleepWells || !wexDualSleep.wellsReleased) return kIOReturnSuccess;
	bool wakingFromSleep = false;
	if(messageType == kIOMessageSystemCapabilityChange && messageArgument) {
		const auto *p = reinterpret_cast<const IOPMSystemCapabilityChangeParameters *>(messageArgument);
		if((p->changeFlags & kIOPMSystemCapabilityWillChange) &&
		   p->fromCapabilities == 0U && p->toCapabilities != 0U) {
			wakingFromSleep = true;
		}
	} else if(messageType == kIOMessageSystemWillPowerOn) {
		wakingFromSleep = true;
	}
	if(wakingFromSleep) {
		auto &c = display13FBPower;
		if(c.lock) {
			bool restored = false;
			IOLockLock(c.lock);
			if(wexDualSleep.wellsReleased && wexDualDSIRestoreWellsLocked(c)) {
				++wexDualSleep.earlyWakeRestores;
				restored = true;
			}
			IOLockUnlock(c.lock);
			if(restored) wexDualDSIPublishDiag();
		}
	}
	return kIOReturnSuccess;
}

static void wexDualDSIArmEarlyWakeNotifier() {
	if(!wexD13SleepWells || wexDualSleep.earlyWakeNotifier) return;
	wexDualSleep.earlyWakeNotifier = registerPrioritySleepWakeInterest(wexDualDSISleepWakeHandler, nullptr, nullptr);
}

// Send MIPI 0x0A (128-byte VESA DSC PPS reconstructed from boot-captured DSC0 registers)
// + MIPI 0x07 (Compression Mode Enable) to BOTH DSI0 & DSI1 (icl_dsi.c intel_dsc_dsi_pps_write).
[[maybe_unused]] static bool wexDualDSISendPps(volatile uint8_t *base) {
	if(!(wexDualSleep.dssCtl2 & (1U << 31))) return true;
	const auto &ds = wexDualSleep.dsc[0];
	uint8_t pps[128] {};
	const uint32_t p0 = ds.pps[0], p1 = ds.pps[1], p2 = ds.pps[2], p3 = ds.pps[3];
	const uint32_t p4 = ds.pps[4], p5 = ds.pps[5], p6 = ds.pps[6], p7 = ds.pps[7];
	const uint32_t p8 = ds.pps[8], p9 = ds.pps[9], p10 = ds.pps[10], p16 = ds.pps[16];
	pps[0] = static_cast<uint8_t>(((p0 & 0xFU) << 4) | ((p0 >> 4) & 0xFU));
	pps[3] = static_cast<uint8_t>((((p0 >> 8) & 0xFU) << 4) | ((p0 >> 12) & 0xFU));
	const uint32_t bpp = p1 & 0x3FFU;
	pps[4] = static_cast<uint8_t>(((bpp >> 8) & 0x3U) |
		(((p0 >> 19) & 1U) << 2) | (((p0 >> 18) & 1U) << 3) |
		(((p0 >> 17) & 1U) << 4) | (((p0 >> 16) & 1U) << 5));
	pps[5] = static_cast<uint8_t>(bpp & 0xFFU);
	auto putBe16 = [&](unsigned off, uint32_t v) {
		pps[off] = static_cast<uint8_t>((v >> 8) & 0xFFU);
		pps[off + 1U] = static_cast<uint8_t>(v & 0xFFU);
	};
	putBe16(6U, p2 & 0xFFFFU);
	putBe16(8U, (p2 >> 16) & 0xFFFFU);
	putBe16(10U, p3 & 0xFFFFU);
	putBe16(12U, (p3 >> 16) & 0xFFFFU);
	putBe16(14U, p16 & 0xFFFFU);
	const uint32_t xmit = p4 & 0x3FFU;
	pps[16] = static_cast<uint8_t>((xmit >> 8) & 0x3U);
	pps[17] = static_cast<uint8_t>(xmit & 0xFFU);
	putBe16(18U, (p4 >> 16) & 0xFFFFU);
	pps[21] = static_cast<uint8_t>(p6 & 0x3FU);
	putBe16(22U, p5 & 0xFFFFU);
	const uint32_t sdec = (p5 >> 16) & 0xFFFU;
	pps[24] = static_cast<uint8_t>((sdec >> 8) & 0xFU);
	pps[25] = static_cast<uint8_t>(sdec & 0xFFU);
	pps[27] = static_cast<uint8_t>((p6 >> 8) & 0x1FU);
	putBe16(28U, (p7 >> 16) & 0xFFFFU);
	putBe16(30U, p7 & 0xFFFFU);
	putBe16(32U, (p8 >> 16) & 0xFFFFU);
	putBe16(34U, p8 & 0xFFFFU);
	pps[36] = static_cast<uint8_t>((p6 >> 16) & 0x1FU);
	pps[37] = static_cast<uint8_t>((p6 >> 24) & 0x1FU);
	putBe16(38U, p9 & 0xFFFFU);
	pps[40] = static_cast<uint8_t>((p9 >> 16) & 0xFU);
	pps[41] = static_cast<uint8_t>(p10 & 0x1FU);
	pps[42] = static_cast<uint8_t>((p10 >> 8) & 0x1FU);
	pps[43] = static_cast<uint8_t>((((p10 >> 16) & 0xFU) << 4) | ((p10 >> 20) & 0xFU));
	for(unsigned i = 0; i < 14U; ++i)
		pps[44U + i] = static_cast<uint8_t>((ds.rcThresh[i / 4U] >> (8U * (i % 4U))) & 0xFFU);
	for(unsigned i = 0; i < 15U; ++i) {
		const uint32_t hw = (ds.rcRange[i / 2U] >> (16U * (i % 2U))) & 0xFFFFU;
		const uint32_t wire = ((hw & 0x1FU) << 11) | (((hw >> 5) & 0x1FU) << 6) | ((hw >> 10) & 0x3FU);
		putBe16(58U + 2U * i, wire);
	}
	for(unsigned port = 0; port < 2U; ++port) {
		const uint32_t pb = 0x6B000U + 0x800U * port;
		if(!wexDualDSIDrainPort(base, port)) return false;
		for(unsigned off = 0; off < 128U; off += 4U) {
			const uint32_t w = uint32_t(pps[off]) | (uint32_t(pps[off + 1U]) << 8) |
				(uint32_t(pps[off + 2U]) << 16) | (uint32_t(pps[off + 3U]) << 24);
			*reinterpret_cast<volatile uint32_t *>(base + pb + 0x104U) = w;
		}
		*reinterpret_cast<volatile uint32_t *>(base + pb + 0x100U) = (1U << 31) | (1U << 30) | (128U << 8) | 0x0AU;
		if(!wexDualDSIDrainPort(base, port)) return false;
		*reinterpret_cast<volatile uint32_t *>(base + pb + 0x100U) = (1U << 30) | (0x0001U << 8) | 0x07U;
		if(!wexDualDSIDrainPort(base, port)) return false;
	}
	wexDualSleep.ppsSent = 1U;
	return true;
}

// Wake Phase 2: Full Cold Rebuild of Dual-Link Command-Mode VESA-DSC MIPI DSI OLED.
// Caller must NOT hold c.lock or fb+0x4220 mutex (holds retained map reference).
static bool wexDualDSIRebuildOnWake(IOMemoryMap *map, const XELP::DSI::Profile &profile) {
	if(!map || !map->getVirtualAddress() || map->getLength() != 0x1000000 ||
	   !wexDualSleep.bootCaptured || !wexDualSleep.dynCaptured) return false;
	auto base = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
	auto irqLock = display13FBIRQ.lock;
	wexDualSleep.seq2Pkts = 0;
	wexDualSleep.lastWakeStage = 7;

	// W6: VBT Seq 10 (POWER_ON) + ppsUs[0]
	if(!wexDualDSIRunVBTSeq(base, irqLock, profile.sequences, 10U)) {
		wexDualSleep.lastError = 201; return false;
	}
	if(profile.ppsUs[0] >= 1000U) IOSleep((profile.ppsUs[0] + 999U) / 1000U);
	wexDualSleep.lastWakeStage = 8;

	// W7: Select MIPI mode on DSI0 & DSI1 BEFORE enabling DDI IO power (icl_dsi.c)
	wexMmioWr(base, 0x6B094U, wexDualSleep.port[0].chkn | 1U);
	wexMmioWr(base, 0x6B894U, wexDualSleep.port[1].chkn | 1U);
	wexDualSleep.lastWakeStage = 9;

	// W8: Enable PWR_WELL_CTL_DDI for DDI A + DDI B (serialized against concurrent TC peers on 0x45454)
	const uint32_t ddiReq = (wexDualSleep.pwDdi ? wexDualSleep.pwDdi : 0x0000000FU) & 0x000AU;
	if(display13FBPower.lock) IOLockLock(display13FBPower.lock);
	wexMmioWr(base, 0x45454U, (wexMmioRd(base, 0x45454U) & ~0x000AU) | ddiReq);
	if(display13FBPower.lock) IOLockUnlock(display13FBPower.lock);
	if(!wexMmioWait(base, 0x45454U, ddiReq >> 1, ddiReq >> 1, 5000U, 10U)) {
		wexDualSleep.lastError = 202; return false;
	}
	wexDualSleep.wakeDDI = wexMmioRd(base, 0x45454U);
	wexDualSleep.lastWakeStage = 10;

	// W9: Verify Combo PHY A & B already initialized (done before PW1 in W2b on DC9 exit; idempotent here)
	static constexpr uint32_t phyBases[2] {0x162000U, 0x6C000U};
	static constexpr uint32_t phyMiscRegs[2] {0x64C00U, 0x64C04U};
	for(unsigned p = 0; p < 2U; ++p) {
		const uint32_t pb = phyBases[p];
		const auto &s = wexDualSleep.phy[p];
		if((wexMmioRd(base, phyMiscRegs[p]) & (1U << 23)) || !(wexMmioRd(base, pb + 0x100U) & (1U << 31))) {
			wexMmioWr(base, phyMiscRegs[p], wexDualSleep.phyMisc[p] & ~(1U << 23));
			wexMmioWr(base, pb + 0x6A0U, (wexMmioRd(base, pb + 0x8A0U) & ~(7U << 29)) | (s.txDw8Ln[0] & (7U << 29)));
			wexMmioWr(base, pb + 0x604U, (wexMmioRd(base, pb + 0x804U) & ~(3U << 20)) | (1U << 20));
			wexMmioWr(base, pb + 0x104U, (wexMmioRd(base, pb + 0x104U) & ~0x00FF00FFU) | (s.compDw1 & 0x00FF00FFU));
			wexMmioWr(base, pb + 0x124U, s.compDw9);
			wexMmioWr(base, pb + 0x128U, s.compDw10);
			if(s.compDw8 & (1U << 24))
				wexMmioWr(base, pb + 0x120U, wexMmioRd(base, pb + 0x120U) | (1U << 24));
			if(s.compDw0 & (1U << 31))
				wexMmioWr(base, pb + 0x100U, wexMmioRd(base, pb + 0x100U) | (1U << 31));
			wexMmioWr(base, pb + 0x014U, (wexMmioRd(base, pb + 0x014U) & ~(1U << 4)) | (s.clDw5 & (1U << 4)));
		}
	}
	wexDualSleep.lastWakeStage = 11;

	// W10: Escape Clock Dividers on DSI0/PHY A and DSI1/PHY B
	for(unsigned d = 0; d < 2U; ++d) {
		const uint32_t db = 0x6B000U + 0x800U * d;
		const uint32_t pb = phyBases[d];
		wexMmioWr(base, db + 0x090U, wexDualSleep.port[d].escDiv);
		wexMmioWr(base, pb + 0x190U, wexDualSleep.phy[d].dphyChkn);
		wexMmioWr(base, pb + 0x1A0U, wexDualSleep.phy[d].mipioDw8);
	}
	wexDualSleep.lastWakeStage = 12;

	// W11: Power ON, configure, and lock DPLL; map & ungate DDI A & B clocks
	const uint32_t pll = wexDualSleep.pll;
	const uint32_t pllReg = 0x46010U + 4U * pll;
	wexMmioWr(base, pllReg, wexMmioRd(base, pllReg) | (1U << 27));
	if(!wexMmioWait(base, pllReg, 1U << 26, 1U << 26, 2000U, 10U)) {
		wexDualSleep.lastError = 203; return false;
	}
	wexMmioWr(base, 0x164284U + 8U * pll, wexDualSleep.pllCfg0);
	wexMmioWr(base, 0x164288U + 8U * pll, wexDualSleep.pllCfg1);
	wexMmioWr(base, pllReg, wexMmioRd(base, pllReg) | (1U << 31));
	if(!wexMmioWait(base, pllReg, 0xCC000000U, 0xCC000000U, 5000U, 10U)) {
		wexDualSleep.lastError = 204; return false;
	}
	if(display13FBPower.lock) IOLockLock(display13FBPower.lock);
	const uint32_t muxNow = wexMmioRd(base, 0x164280U);
	wexMmioWr(base, 0x164280U, (muxNow & ~0x0C0FU) | pll | (pll << 2));
	if(display13FBPower.lock) IOLockUnlock(display13FBPower.lock);
	wexDualSleep.lastWakeStage = 13;

	// W12: Configure Combo PHY A & B lanes, voltage swing, loadgen, and DPHY timing
	for(unsigned p = 0; p < 2U; ++p) {
		const uint32_t pb = phyBases[p];
		const auto &s = wexDualSleep.phy[p];
		wexMmioWr(base, pb + 0x028U, (wexMmioRd(base, pb + 0x028U) & ~0xF0U) | (s.clDw10 & 0xF0U));
		wexMmioWr(base, pb + 0x390U, (wexMmioRd(base, pb + 0x390U) & ~(1U << 31)) | (s.txDw4Aux & (1U << 31)));
		for(unsigned ln = 0; ln < 4U; ++ln) {
			const uint32_t r = pb + 0x890U + 0x100U * ln;
			wexMmioWr(base, r, (wexMmioRd(base, r) & ~(1U << 31)) | (s.txDw4Ln[ln] & (1U << 31)));
		}
		wexMmioWr(base, pb + 0x388U, s.txDw2Aux);
		wexMmioWr(base, pb + 0x688U, s.txDw2Ln0);
		wexMmioWr(base, pb + 0x304U, s.pcsDw1Aux);
		wexMmioWr(base, pb + 0x604U, s.pcsDw1Ln0);
		wexMmioWr(base, pb + 0x014U, wexMmioRd(base, pb + 0x014U) | 3U);
		// Clear TX_DW5 bit 31, program swing/cursor, then set bit 31 (icl_dsi.c)
		wexMmioWr(base, pb + 0x694U, s.txDw5Ln0 & ~(1U << 31));
		wexMmioWr(base, pb + 0x394U, s.txDw5Aux & ~(1U << 31));
		wexMmioWr(base, pb + 0x390U, s.txDw4Aux);
		for(unsigned ln = 0; ln < 4U; ++ln)
			wexMmioWr(base, pb + 0x890U + 0x100U * ln, s.txDw4Ln[ln]);
		wexMmioWr(base, pb + 0x694U, s.txDw5Ln0);
		wexMmioWr(base, pb + 0x394U, s.txDw5Aux);
		wexMmioWr(base, pb + 0x180U, s.dphyParam);
		wexMmioWr(base, pb + 0x184U, s.dphyTa);
		if(s.dphyTaParam != UINT32_MAX) wexMmioWr(base, pb + 0x188U, s.dphyTaParam);
	}
	wexDualSleep.lastWakeStage = 14;

	// W13: Enable DDI_BUF_CTL_A & DDI_BUF_CTL_B, wait not idle (lanes now driven to LP-11),
	// run the leading DELAY/GPIO panel reset pulse of Seq 2 while lanes are in LP-11 and BEFORE
	// TRANS_DDI_FUNC_CTL starts driving HS clock (matebook-e-dsi.patch / MIPI D-PHY spec!),
	// then gate DDI A/B clocks (icl_dsi.c line 1155).
	wexMmioWr(base, 0x64000U, (wexDualSleep.ddiBuf[0] & ~0x80U) | (1U << 31));
	wexMmioWr(base, 0x64100U, (wexDualSleep.ddiBuf[1] & ~0x80U) | (1U << 31));
	if(!wexMmioWait(base, 0x64000U, 0x80000080U, 0x80000000U, 2000U, 10U) ||
	   !wexMmioWait(base, 0x64100U, 0x80000080U, 0x80000000U, 2000U, 10U)) {
		wexDualSleep.lastError = 205; return false;
	}
	if(!wexDualDSIRunVBTSeq(base, irqLock, profile.sequences, 2U, nullptr, WEXSeqPart::ResetOnly)) {
		wexDualSleep.lastError = 211; return false;
	}
	if(display13FBPower.lock) IOLockLock(display13FBPower.lock);
	wexMmioWr(base, 0x164280U, wexMmioRd(base, 0x164280U) | 0x0C00U);
	if(display13FBPower.lock) IOLockUnlock(display13FBPower.lock);
	wexDualSleep.lastWakeStage = 15;

	// W14: Program DSI0 & DSI1 timings, timeouts, dual-link splitter (BEFORE TRANS_DDI_FUNC_CTL!),
	// protocol, and function enable (icl_dsi.c gen11_dsi_configure_transcoder)
	for(unsigned d = 0; d < 2U; ++d) {
		const uint32_t db = 0x6B000U + 0x800U * d;
		const auto &s = wexDualSleep.port[d];
		wexMmioWr(base, db + 0x088U, s.initTime);
		wexMmioWr(base, db + 0x080U, s.dphyParam);
		wexMmioWr(base, db + 0x084U, s.taParam);
		if(s.dsiTaParam != UINT32_MAX) wexMmioWr(base, db + 0x098U, s.dsiTaParam);
		wexMmioWr(base, db + 0x000U, s.htotal);
		wexMmioWr(base, db + 0x008U, s.hsync);
		wexMmioWr(base, db + 0x00CU, s.vtotal);
		wexMmioWr(base, db + 0x014U, s.vsync);
		wexMmioWr(base, db + 0x010U, s.vblank);
		wexMmioWr(base, db + 0x028U, s.vsyncShift);
		if(s.pwaitTo != UINT32_MAX) wexMmioWr(base, db + 0x040U, s.pwaitTo);
		wexMmioWr(base, db + 0x044U, s.hsTxTo & 0xFFFF0000U);
		wexMmioWr(base, db + 0x048U, s.lpRxTo & 0x0000FFFFU);
		wexMmioWr(base, db + 0x04CU, s.taTo & 0x0000FFFFU);
		if(s.dsi50 != UINT32_MAX) wexMmioWr(base, db + 0x050U, s.dsi50);
		wexMmioWr(base, db + 0x0C0U, s.calib);
		wexMmioWr(base, db + 0x034U, 0U);
		if(s.cmdTxCtl != UINT32_MAX && (s.cmdTxCtl & (1U << 24)))
			wexMmioWr(base, db + 0x0D0U, wexMmioRd(base, db + 0x0D0U) | (1U << 24));
		wexMmioWr(base, db + 0x070U, s.perUpd);
		wexMmioWr(base, db + 0x074U, s.perWin);
		wexMmioWr(base, db + 0x030U, s.transport & ~(1U << 20));
		wexMmioWr(base, db + 0x404U, s.transFunc2);
	}
	// Configure dual-link stream splitter BEFORE enabling TRANS_DDI_FUNC_CTL (icl_dsi.c line 821)
	wexMmioWr(base, 0x78000U, wexDualSleep.dssCtl1 & ~((1U << 30) | (1U << 29) | (1U << 28)));
	wexMmioWr(base, 0x78004U, wexDualSleep.dssCtl2 & 0x00000FFFU);
	for(unsigned d = 0; d < 2U; ++d) {
		const uint32_t db = 0x6B000U + 0x800U * d;
		wexMmioWr(base, db + 0x400U, wexDualSleep.port[d].transFunc);
	}
	if(!wexMmioWait(base, 0x6B030U, 1U << 20, 1U << 20, 20000U, 50U) ||
	   !wexMmioWait(base, 0x6B830U, 1U << 20, 1U << 20, 20000U, 50U)) {
		wexDualSleep.lastError = 206; return false;
	}
	if(!wexMmioWait(base, 0x6B0D8U, 0x30001U, 0U, 5000U, 20U) ||
	   !wexMmioWait(base, 0x6B8D8U, 0x30001U, 0U, 5000U, 20U)) {
		wexDualSleep.lastError = 207; return false;
	}
	wexDualSleep.lastWakeStage = 16;

	// W15: VBT Seq 2 (INIT_OTP packet body — skipping leading reset pulse already executed in LP-11 at W13,
	// and muting DCS 0x51 to 0x0000 so Display On happens silently in OLED black with zero GRAM flash!),
	// followed by MIPI 0x0A (128-byte DSC PPS) + 0x07 (Compression Mode ON) per icl_dsi.c
	wexDualSleep.ppsSent = 0U;
	if(!wexDualDSIRunVBTSeq(base, irqLock, profile.sequences, 2U, &wexDualSleep.seq2Pkts, WEXSeqPart::AfterReset, true)) {
		wexDualSleep.lastError = 208; return false;
	}
	IOSleep(1);
	if(!wexDualDSISendPps(base)) {
		wexDualSleep.lastError = 210; return false;
	}
	wexDualSleep.lastWakeStage = 17;

	// W16: Restore Pipe A config, VESA DSC0/DSC1 PPS+RC+DSS_CTL1/2, DDB & Watermarks, then enable Transcoders
	wexMmioWr(base, 0x6001CU, wexDualSleep.pipeSrcSz);
	wexMmioWr(base, 0x70030U, wexDualSleep.pipeMisc);
	wexMmioWr(base, 0x70034U, wexDualSleep.pipeMisc2);
	wexMmioWr(base, 0x70038U, wexDualSleep.pipeBottom);
	wexMmioWr(base, 0x70028U, wexDualSleep.pipeArb | (1U << 13));
	wexMmioWr(base, 0x7003CU, wexDualSleep.pipeDbox);
	wexMmioWr(base, 0x4A400U, wexDualSleep.pipeGamma);
	wexMmioWr(base, 0x49028U, wexDualSleep.pipeCsc);
	for(unsigned k = 0; k < 2U; ++k) {
		const uint32_t kb = 0x78000U + 0x100U * k;
		const auto &ds = wexDualSleep.dsc[k];
		for(unsigned i = 0; i < 8U; ++i) wexMmioWr(base, kb + 0x008U + 4U * i, ds.rcRange[i]);
		for(unsigned i = 0; i < 4U; ++i) wexMmioWr(base, kb + 0x054U + 4U * i, ds.rcThresh[i]);
		for(unsigned i = 0; i < 20U; ++i) wexMmioWr(base, kb + 0x070U + 4U * i, ds.pps[i]);
	}
	wexMmioWr(base, 0x78000U, wexDualSleep.dssCtl1);
	wexMmioWr(base, 0x78004U, wexDualSleep.dssCtl2);
	for(unsigned i = 0; i < 8U; ++i) {
		wexMmioWr(base, 0x70240U + 4U * i, wexDualSleep.planeWm[i]);
		wexMmioWr(base, 0x70140U + 4U * i, wexDualSleep.curWm[i]);
	}
	wexMmioWr(base, 0x70268U, wexDualSleep.planeWmt);
	wexMmioWr(base, 0x7027CU, wexDualSleep.planeDdb);
	wexMmioWr(base, 0x70168U, wexDualSleep.curWmt);
	wexMmioWr(base, 0x7017CU, wexDualSleep.curDdb);

	// Re-issue DSI timing writes & enable Transcoders DSI0 & DSI1
	for(unsigned d = 0; d < 2U; ++d) {
		const uint32_t db = 0x6B000U + 0x800U * d;
		const auto &s = wexDualSleep.port[d];
		wexMmioWr(base, db + 0x000U, s.htotal);
		wexMmioWr(base, db + 0x008U, s.hsync);
		wexMmioWr(base, db + 0x00CU, s.vtotal);
		wexMmioWr(base, db + 0x014U, s.vsync);
		wexMmioWr(base, db + 0x010U, s.vblank);
		wexMmioWr(base, db + 0x028U, s.vsyncShift);
	}
	// Match exact boot DPCLKA_CFGCR0 gate state (0x01e07005) before enabling transcoders (serialized against TC peers)
	if(display13FBPower.lock) IOLockLock(display13FBPower.lock);
	wexMmioWr(base, 0x164280U, (wexMmioRd(base, 0x164280U) & ~0x0C0FU) | (wexDualSleep.dpclka & 0x0C0FU));
	if(display13FBPower.lock) IOLockUnlock(display13FBPower.lock);
	wexMmioWr(base, 0x7B008U, wexDualSleep.port[0].transConf | (1U << 31));
	wexMmioWr(base, 0x7B808U, wexDualSleep.port[1].transConf | (1U << 31));
	if(!wexMmioWait(base, 0x7B008U, 0xC0000000U, 0xC0000000U, 20000U, 500U) ||
	   !wexMmioWait(base, 0x7B808U, 0xC0000000U, 0xC0000000U, 20000U, 500U)) {
		wexDualSleep.lastError = 209; return false;
	}
	wexDualSleep.lastWakeStage = 18;

	// W17: Enable Plane 1 A, Cursor A, and Command-Mode Periodic Frame Update
	wexMmioWr(base, 0x70188U, wexDualSleep.planeStride);
	wexMmioWr(base, 0x7018CU, wexDualSleep.planePos);
	wexMmioWr(base, 0x70190U, wexDualSleep.planeSize);
	wexMmioWr(base, 0x701A0U, wexDualSleep.planeAuxDist);
	wexMmioWr(base, 0x701A4U, wexDualSleep.planeOff);
	wexMmioWr(base, 0x701A8U, wexDualSleep.planeAuxOff);
	wexMmioWr(base, 0x701CCU, wexDualSleep.planeColor);
	wexMmioWr(base, 0x70180U, wexDualSleep.planeCtl);
	wexMmioWr(base, 0x7019CU, wexDualSleep.planeSurf);
	wexMmioWr(base, 0x70088U, wexDualSleep.curPos);
	wexMmioWr(base, 0x70080U, wexDualSleep.curCtl);
	wexMmioWr(base, 0x70084U, wexDualSleep.curBase);
	wexMmioWr(base, 0x6B834U, wexDualSleep.port[1].cmdFrmCtl);
	wexMmioWr(base, 0x6B034U, wexDualSleep.port[0].cmdFrmCtl | (1U << 29) | 1U);

	// Wait for 2 real frame increments proving live 60 Hz Command-Mode TE + DSC scanout
	wexDualSleep.wakeFrameBefore = wexMmioRd(base, 0x70040U);
	wexDualSleep.wakeFrameAfter = wexDualSleep.wakeFrameBefore;
	for(unsigned ms = 0; ms < 120U; ++ms) {
		const uint32_t cur = wexMmioRd(base, 0x70040U);
		wexDualSleep.wakeFrameAfter = cur;
		if(uint32_t(cur - wexDualSleep.wakeFrameBefore) >= 2U &&
		   uint32_t(cur - wexDualSleep.wakeFrameBefore) < 0x80000000U) break;
		IOSleep(2);
	}
	wexDualSleep.lastWakeStage = 19;

	// W18: Arm Pipe A VBlank (full restoreAfterPowerLoss if FB0 is first to wake,
	// or extendActivePipes if external Type-C FB1 already restored Master + Pipe B!).
	auto &irq = display13FBIRQ;
	if(irq.lock && irq.base) {
		Display13FBIRQIO irqIO{irq.base};
		const auto saved = IOSimpleLockLockDisableInterrupt(irq.lock);
		const auto st = (irq.powerLost || !irq.state.enabled)
			? Display13FBIRQ::restoreAfterPowerLoss(irqIO, irq.state, irq.admittedPipes)
			: Display13FBIRQ::extendActivePipes(irqIO, irq.state, irq.admittedPipes);
		wexDualSleep.irqRestoreStatus = static_cast<uint32_t>(st);
		if(st == Display13FBIRQ::Status::Complete) {
			irq.powerLost = false;
			irq.rearmPending = false;
			wexDSISleepState.irqMasked = 0U;
		}
		IOSimpleLockUnlockEnableInterrupt(irq.lock, saved);
	}
	wexDualSleep.lastWakeStage = 20;
	wexDualSleep.dsiQuiesced = 0U;
	wexDualSleep.dsiNeedRebuild = 0U;
	++wexDualSleep.wakeCycles;

	// W19: Schedule deferred OLED unblank (restores user DCS 0x51 brightness once WindowServer pushes
	// >=2 fresh frames + 2 TE scanout frames, with a 550 ms failsafe). Eliminates any transition flash.
	if(!wexDualSleep.unblankCall) {
		wexDualSleep.unblankCall = thread_call_allocate(wexDualDSIUnblankCallback, nullptr);
	}
	if(wexDualSleep.unblankCall) {
		__atomic_store_n(&wexDualSleep.unblankFlipStart, __atomic_load_n(&wexDSIFlipDiag[1], __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
		__atomic_fetch_add(&wexDualSleep.unblankGen, 1U, __ATOMIC_ACQ_REL);
		__atomic_store_n(&wexDualSleep.pendingUnblank, 1U, __ATOMIC_RELEASE);
		uint64_t deadline = 0;
		clock_interval_to_deadline(25U, kMillisecondScale, &deadline);
		thread_call_enter_delayed(wexDualSleep.unblankCall, deadline);
	} else {
		const uint32_t savedLvl = __atomic_load_n(&wexDSIDCSUserLevel12, __ATOMIC_ACQUIRE);
		const uint32_t restoreLvl = (savedLvl >= 0x0040U && savedLvl <= 0x0FFFU) ? savedLvl : 0x0800U;
		dsiSendDualLinkDCS51(base, restoreLvl, 2000);
	}
	wexDualSleep.lastWakeStage = 21;
	wexDualDSIPublishDiag();
	return true;
}

#endif // KERNEL
