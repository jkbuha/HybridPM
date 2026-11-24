//  HybridPM for the Acer Nitro ANV15-52 (i9-13900H) - ATTRIBUTION NOTICE: this file is a MODIFIED copy of XE-PM,
//  src/NootedGreen/kern_xepm.cpp in https://github.com/JulioNectar/Hackintosh-XPS13Plus-IrisXe-Tahoe at commit
//  99631db20ad841bb5d5f3934e4ffa4dc09f92dee (NootedGreen fork by JulioNectar; NootedGreen by StezzaPilot), licensed
//  under the Thou Shalt Not Profit License 1.0 (LICENSE-TSNPL-1.0.txt beside this file); this file is under the same
//  license. Changes: taken out of NootedGreen into a standalone
//  Lilu plugin; boot-args and sysctls renamed (-hpm, hpmepp, hpmcst, hpmd3, hpmpl1; debug.hybridpm); the D3hot step is
//  opt-in (hpmd3=1) instead of always on; log prefix HybridPM. The logic of the six steps is unchanged.
//  Victus fork (TrDiTu/HybridPM, branch victus): adds XE-HWPAUTO from the Victus NootedGreen patch v8 - HWP desired = 0
//  (autonomous clock), on by default here; hpmauto=0 or sysctl debug.hybridpm.hwpauto=0 turns it off.
//  Step 1 on hybrid cores: P-cores convert a lower max from XCPM (Low Power Mode) instead of raising it to the highest,
//  and E-cores keep XCPM's request.
//
//  XE-PM: CPU performance and idle power profile for hybrid Alder Lake / Raptor Lake (and Tiger Lake) under XCPM.
//  On by default; -nohpm leaves XCPM alone (hpm=W also sets PL1 = W watts). Everything is applied 20 s after the patcher loads (system up), re-checked at 60 s.
//
//  1. HWP units (hybrid P-cores). XCPM writes IA32_HWP_REQUEST (0x774) max/desired in 100 MHz ratio units (max = the
//     TURBO_RATIO_LIMIT value, 50 on an i7-1360P). On hybrid P-cores one HWP performance unit is ~78.7 MHz (Linux
//     intel_pstate hybrid scaling factor 78741; HWP_CAPABILITIES highest = 64 for 5.0 GHz), so max 50 caps them at
//     ~3.9 GHz. The static XCPM routine at _xcpm_enable_pstate_ctrs+0x1190 (macOS 26.7.1 25G241) takes the target
//     multiplier and writes the local CPU's request; it is routed, and after Apple's write the request is rescaled.
//     On a hybrid P-core (CPUID 0x1A core type 0x40) max and desired both scale by highest / turbo, where turbo is
//     the 1-core ratio of TURBO_RATIO_LIMIT (0x1AD bits 7:0), the 100 MHz ratio that reaches the highest perf. XCPM's
//     full max becomes the highest; a lower max it asks for (Low Power Mode, thermal) stays proportionally lower.
//     E-cores already count 100 MHz units and keep XCPM's request. Non-hybrid cores whose highest perf exceeds the
//     requested max keep the original rule (max -> highest, desired -> desired * highest / max). The route is
//     installed only after the prologue and the write site match byte for byte.
//  2. EPP. XCPM's frequency vector asks EPP 0x80. On ADL/RPL mobile parts that clips one-core turbo (Intel, Linux 5.17
//     intel_pstate: EPP <= 102 needed). The profile writes EPP 96 (hpmepp=N to choose, sysctl debug.hybridpm.epp).
//  3. Energy-efficient turbo off (MSR_POWER_CTL 0x1FC bit 19).
//  4. XCPM idle table (_xcpm_cstate_table): for the spoofed CPU it has C8 (0x40) and C10 (0x60) disabled and C3 (0x10,
//     not an ADL/RPL/TGL state) enabled, so cores stop at C6 or fall back to C1. C8/C10 are enabled and C3 disabled,
//     only if the three entries carry exactly those hints.
//  5. D3hot for PCI functions macOS has no driver for (IPU camera, GNA, ISH, DPTF participant, Thunderbolt/USB4 DMA),
//     by device id, only when nothing is attached (or only a client that never matched).
//  6. Optional sustained power limit: hpm=W (profile + PL1) or hpmpl1=W writes PL1 in the MCHBAR RAPL register (0x59A0; the MSR 0x610 PL1
//     is already higher on these machines and the lower of the two applies). Left alone without the boot-arg. On the
//     XPS 13 Plus, 22 W gave +23 % on a 45 s all-core load at ~85 C; 25 W and 28 W reached 93-94 C and ran slower.
//  Measured on a Dell XPS 13 Plus 9320 (i7-1360P): Geekbench 7 single-core 1269 -> 1697, multi-core 5859 -> 6148,
//  one-thread clock 3.3 -> 4.3-4.85 GHz, idle package ~4.6 -> ~3.3 W.
#include <Headers/kern_api.hpp>
#include <Headers/kern_patcher.hpp>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOMessage.h>
#include <IOKit/acpi/IOACPIPlatformDevice.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <sys/proc.h>
#include <sys/sysctl.h>

extern "C" void mp_rendezvous_no_intrs(void (*fn)(void *), void *arg);
extern "C" int cpu_number(void);

static inline uint64_t xpRdmsr(uint32_t m) { uint32_t lo, hi; asm volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(m)); return ((uint64_t)hi << 32) | lo; }
static inline void xpWrmsr(uint32_t m, uint64_t v) { asm volatile("wrmsr" : : "c"(m), "a"((uint32_t)v), "d"((uint32_t)(v >> 32))); }

static bool gXpOn = false;
static int gXpHwp = 0, gXpEpp = -1;                 // sysctl debug.hybridpm.hwp / .epp (root)
// XE-HWPAUTO (Victus patch v8): 1 = clear the HWP desired-performance field so the core picks its own clock (autonomous
// HWP, like Linux intel_pstate). XCPM writes a low "desired" on a core it just moved a thread to and raises it only on
// its next control tick; with XNU moving a single thread across 2-16 P-cores per second the clock kept dropping.
// On the i7-12650H (NootedGreen XE-PM) GB7 went 1191/5637 -> 2030/9646. sysctl debug.hybridpm.hwpauto (live, root)
// or boot-arg hpmauto=0|1; default 1 in this fork.
static int gXpAuto = 1;
static int gXpEet = 0, gXpCst = 0, gXpD3 = 0, gXpRoute = 0;   // status
static bool gXpD3Want = false;   // hpmd3=1 turns the D3hot step on
static mach_vm_address_t gXpOrgSetMult = 0, gXpCstPtr = 0;
static bool gXpCstWant = true;   // hpmcst=0 keeps XCPM's idle table (coil whine from deep C-state transitions)

// ─── 1/2: XCPM HWP request ───────────────────────────────────────────────────────────────────────────────────────
// Core type of the CPU this runs on: CPUID 0x1A EAX[31:24], 0x40 P-core, 0x20 E-core; 0 without hybrid (CPUID 7 EDX[15]).
static inline uint32_t xpCoreType() {
	uint32_t a, b, c, d;
	asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(d) : "a"(7), "c"(0));
	if (!(d & (1U << 15))) return 0;
	asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(d) : "a"(0x1A), "c"(0));
	return a >> 24;
}

// Max and desired of an HWP request (0x774 or 0x772) as XCPM wrote them, in 100 MHz ratios, converted to this core's
// HWP units (see step 1). Without a usable turbo ratio a P-core falls back to the original rule.
static uint64_t xpRescaleAs(uint64_t v, uint32_t hi, uint32_t type, uint32_t turbo) {
	const uint32_t max = (uint32_t)(v >> 8) & 0xff, des = (uint32_t)(v >> 16) & 0xff;
	if (!max || hi >= 0xff || type == 0x20) return v;
	uint32_t ref = hi > max ? max : 0;
	if (type == 0x40 && turbo && turbo < hi) ref = turbo;
	if (!ref) return v;
	uint32_t m = (max * hi + ref / 2) / ref, d = des ? (des * hi + ref / 2) / ref : 0;
	if (m > hi) m = hi;
	if (d > m) d = m;
	return (v & ~0xFFFF00ULL) | ((uint64_t)m << 8) | ((uint64_t)d << 16);
}

// P-core reference for the package request: highest perf (0x771) and 1-core turbo ratio (0x1AD), recorded the first
// time this runs on a P-core. Under package control every core follows 0x772, so its max must be converted to P-core
// units whichever core XCPM happens to write it from; an E-core alone would leave the P-cores capped (~3.9 GHz).
static volatile uint32_t gXpPHi = 0, gXpPTurbo = 0;

static uint64_t xpRescale(uint64_t v, uint32_t hi) {
	const uint32_t type = xpCoreType();
	const uint32_t turbo = type == 0x40 ? (uint32_t)(xpRdmsr(0x1AD) & 0xff) : 0;
	if (type == 0x40 && !gXpPHi && hi && hi < 0xff) { gXpPTurbo = turbo; gXpPHi = hi; }
	return xpRescaleAs(v, hi, type, turbo);
}

static uint64_t xpRescalePkg(uint64_t v, uint32_t hi) {
	const uint32_t phi = gXpPHi, pturbo = gXpPTurbo;
	if (xpCoreType() == 0x20 && phi) return xpRescaleAs(v, phi, 0x40, pturbo);
	return xpRescale(v, hi);
}

static uint64_t xpSetMult(uint64_t mult, uint64_t a1, uint64_t a2, uint64_t a3) {   // only edi is used by Apple
	const uint64_t r = FunctionCast(xpSetMult, gXpOrgSetMult)(mult, a1, a2, a3);
	// XCPM calls this before it enables HWP; the HWP MSRs #GP until IA32_PM_ENABLE bit 0 is set.
	if (gXpHwp && (xpRdmsr(0x770) & 1)) {
		const uint64_t v = xpRdmsr(0x774);
		if (v & (1ULL << 42)) {
			// Package control: this core follows IA32_HWP_REQUEST_PKG (0x772), which XCPM
			// fills in the same 100 MHz units. Rescale it to P-core units (also when XCPM
			// writes it from an E-core, using the recorded P-core reference); E-cores clip
			// to their own limit. HWPAUTO applies here too: desired 0 lets each core pick.
			const uint64_t pv = xpRdmsr(0x772);
			uint64_t np = xpRescalePkg(pv, (uint32_t)(xpRdmsr(0x771) & 0xff));
			if (gXpAuto) np &= ~0xFF0000ULL;
			if (gXpEpp >= 0) np = (np & ~0xFF000000ULL) | ((uint64_t)gXpEpp << 24);
			if (np != pv) xpWrmsr(0x772, np);
			return r;
		}
		uint64_t nv = xpRescale(v, (uint32_t)(xpRdmsr(0x771) & 0xff));
		if (gXpAuto) nv &= ~0xFF0000ULL;   // desired = 0: autonomous selection inside [min, max], guided by EPP
		if (gXpEpp >= 0) nv = (nv & ~0xFF000000ULL) | ((uint64_t)gXpEpp << 24);
		if (nv != v) xpWrmsr(0x774, nv);
	}
	return r;
}

// ─── 3: energy-efficient turbo ───────────────────────────────────────────────────────────────────────────────────
static void xpEetOne(void *) {
	const uint64_t v = xpRdmsr(0x1FC);
	if (!(v & (1ULL << 19))) xpWrmsr(0x1FC, v | (1ULL << 19));
}

// ─── 4: XCPM idle table ──────────────────────────────────────────────────────────────────────────────────────────
// on = C8/C10 enabled, C3 disabled; !on = XCPM's own table back. Returns 1 (fix on), 0 (stock), 2-4 errors.
static int xpCstSet(bool on) {
	uint8_t *tab = gXpCstPtr ? *reinterpret_cast<uint8_t **>(gXpCstPtr) : nullptr;
	if (!tab) return 2;
	auto hint = [&](int i) { return *reinterpret_cast<volatile uint32_t *>(tab + i * 24 + 4); };
	auto en = [&](int i) { return reinterpret_cast<volatile uint32_t *>(tab + i * 24 + 8); };
	if (hint(0) != 0x60 || hint(2) != 0x40 || hint(6) != 0x10) return 3;
	const uint32_t want = on ? 1 : 0;
	if (*en(0) == want && *en(2) == want && *en(6) == !want) return on ? 1 : 0;
	if (MachInfo::setKernelWriting(true, KernelPatcher::kernelWriteLock) != KERN_SUCCESS) return 4;
	*en(0) = want; *en(2) = want; *en(6) = !want;
	MachInfo::setKernelWriting(false, KernelPatcher::kernelWriteLock);
	return on ? 1 : 0;
}
static int xpCstFix() { return xpCstSet(gXpCstWant); }

// ─── 5: D3hot for driverless functions ───────────────────────────────────────────────────────────────────────────
static int xpD3() {
	static const uint16_t ids[] = {
		0xa75d, 0x465d, 0x9a19,           // IPU6 camera (RPL-P, ADL-P, TGL)
		0xa74f, 0x464f, 0x9a11,           // GNA
		0x51fc, 0x54fc, 0xa0fc,           // ISH (ADP-P, ADP-N, TGP-LP)
		0xa71d, 0x461d, 0x9a03,           // DPTF processor participant
		0xa73e, 0xa76d, 0x463e, 0x466d, 0x9a1b, 0x9a1d,   // Thunderbolt 4 / USB4 DMA (macOS has no host driver here)
	};
	int n = 0;
	OSIterator *it = IOService::getMatchingServices(IOService::serviceMatching("IOPCIDevice"));
	if (!it) return 0;
	while (auto *o = it->getNextObject()) {
		auto *d = OSDynamicCast(IOPCIDevice, o);
		if (!d) continue;
		if (IOService *cl = d->getClient())   // e.g. a USBToolBox instance on the TBT DMA that never matched
			if (cl->getState() & (kIOServiceMatchedState | kIOServiceRegisteredState)) continue;
		const uint32_t id = d->configRead32(0);
		if ((id & 0xffff) != 0x8086) continue;
		bool want = false;
		for (uint16_t w : ids) if (w == (id >> 16)) want = true;
		uint8_t pm = 0;
		if (!want || !d->findPCICapability(kIOPCIPowerManagementCapability, &pm) || !pm) continue;
		const uint16_t cs = d->configRead16(pm + 4);
		if ((cs & 3) != 3) { d->configWrite16(pm + 4, (uint16_t)(cs | 3)); n++; }
	}
	it->release();
	return n;
}

// ─── 6: MCHBAR PL1 ───────────────────────────────────────────────────────────────────────────────────────────────
static int gXpPl1 = 0, gXpPl1Set = 0;   // requested watts, written value (1/8 W units) read back
static void xpPl1() {
	if (gXpPl1 <= 0) return;
	uint64_t mch = 0;
	OSIterator *it = IOService::getMatchingServices(IOService::serviceMatching("IOPCIDevice"));
	if (!it) return;
	while (auto *o = it->getNextObject()) {
		auto *d = OSDynamicCast(IOPCIDevice, o);
		if (d && !d->getBusNumber() && !d->getDeviceNumber() && !d->getFunctionNumber()) {
			const uint64_t v = ((uint64_t)d->configRead32(0x4C) << 32) | d->configRead32(0x48);
			if (v & 1) mch = v & 0x7FFFFE0000ULL;
			break;
		}
	}
	it->release();
	if (!mch) return;
	const uint32_t unit = (uint32_t)(xpRdmsr(0x606) & 0xF);   // power unit 1/2^n W (3 -> 1/8 W)
	IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(mch + 0x5000, 0x1000, kIODirectionInOut);
	if (!md) return;
	if (IOMemoryMap *mm = md->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapInhibitCache)) {
		auto *lo = reinterpret_cast<volatile uint32_t *>(mm->getVirtualAddress() + 0x9A0);
		auto *hi = reinterpret_cast<volatile uint32_t *>(mm->getVirtualAddress() + 0x9A4);
		if (!(*hi & 0x80000000U)) {   // lock bit 63
			const uint32_t want = (uint32_t)gXpPl1 << unit;
			if (want && want <= 0x7FFF && (*lo & 0x7FFF) != want) *lo = (*lo & ~0x7FFFU) | want | 0x8000U;   // + enable
			gXpPl1Set = (int)(*lo & 0x7FFF);
		} else gXpPl1Set = -1;
		mm->release();
	}
	md->release();
}

static void xpApply(thread_call_param_t, thread_call_param_t) {
	xpPl1();
	gXpCst = xpCstFix();
	if (gXpD3Want) gXpD3 += xpD3();
	if (!gXpEet) { mp_rendezvous_no_intrs(xpEetOne, nullptr); gXpEet = (int)((xpRdmsr(0x1FC) >> 19) & 1); }
	if (gXpOrgSetMult) gXpHwp = 1;   // takes effect at XCPM's next request on each CPU
	IOLog("HybridPM: profile on: HWP rescale %d (route %d), EPP %d, EE turbo off %d, C8/C10 %d, D3 %d, PL1 %d W (0x%x), HWPAUTO %d\n",
	      gXpHwp, gXpRoute, gXpEpp, gXpEet, gXpCst, gXpD3, gXpPl1, gXpPl1Set, gXpAuto);
}

// ─── sensors (always registered, read only): debug.hybridpm.sensors ──────────────────────────────────────────────────
// The stack has no working CPU temperature source (SMCProcessor finds no instances), so the menu-bar tool reads this:
// struct { u32 version 1, ncpu, tjmax, pkg_temp_c; u8 core_temp_c[32]; u8 core_type[32] (0x40 P, 0x20 E);
//          u32 energy_unit_bits; u32 pad; u64 pkg_energy (0x611), ia_energy (0x639), gt_energy (0x641) }.
// Temperatures are TjMax minus the digital readout of IA32_THERM_STATUS / IA32_PACKAGE_THERM_STATUS.
struct XpSensors { uint32_t ver, ncpu, tjmax, pkg; uint8_t core[32], type[32]; uint32_t eunit, pad; uint64_t epkg, eia, egt; };
static XpSensors gXpSens;
static void xpSensOne(void *) {
	const int c = cpu_number();
	if (c < 0 || c >= 32) return;
	const uint32_t tj = (uint32_t)(xpRdmsr(0x1A2) >> 16) & 0xff, dro = (uint32_t)(xpRdmsr(0x19C) >> 16) & 0x7f;
	gXpSens.core[c] = (uint8_t)(tj > dro ? tj - dro : 0);
	uint32_t r[4];
	asm volatile("cpuid" : "=a"(r[0]), "=b"(r[1]), "=c"(r[2]), "=d"(r[3]) : "a"(0x1A), "c"(0));
	gXpSens.type[c] = (uint8_t)(r[0] >> 24);
	__sync_fetch_and_add(&gXpSens.ncpu, 1);
}
// The sample runs a cross-CPU rendezvous and reads the RAPL energy MSRs, so its
// result is cached: a reader gets at most one refresh every 500 ms. That bounds
// the cost (otherwise every read halts all CPUs) and the time resolution of the
// RAPL energy counters, which at a high sampling rate are a power side channel.
static uint64_t gXpSensAtNs = 0;
static void xpSensRefresh() {
	bzero(&gXpSens, sizeof(gXpSens));
	gXpSens.ver = 1;
	mp_rendezvous_no_intrs(xpSensOne, nullptr);
	gXpSens.tjmax = (uint32_t)(xpRdmsr(0x1A2) >> 16) & 0xff;
	const uint32_t pd = (uint32_t)(xpRdmsr(0x1B1) >> 16) & 0x7f;
	gXpSens.pkg = gXpSens.tjmax > pd ? gXpSens.tjmax - pd : 0;
	gXpSens.eunit = (uint32_t)(xpRdmsr(0x606) >> 8) & 0x1f;
	gXpSens.epkg = xpRdmsr(0x611) & 0xffffffffULL;
	gXpSens.eia = xpRdmsr(0x639) & 0xffffffffULL;
	gXpSens.egt = xpRdmsr(0x641) & 0xffffffffULL;
}
static int xpSensors SYSCTL_HANDLER_ARGS {
	// Root only: an unprivileged process must not be able to read per-core
	// temperature and RAPL energy (a power side channel), nor trigger the
	// all-CPU rendezvous the refresh performs.
	if (proc_suser(req->p) != 0)
		return EPERM;
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	if (gXpSensAtNs == 0 || ns - gXpSensAtNs >= 500000000ULL) {
		xpSensRefresh();
		gXpSensAtNs = ns;
	}
	return SYSCTL_OUT(req, &gXpSens, sizeof(gXpSens));
}

// ─── Local experiment: ASPM L1.1/L1.2 + CLKREQ on the NVMe link (00:06.0 -> 01:00.0) ─────────────────────────────
// Read-only report: debug.hybridpm.l1ss. Explicit trigger only: debug.hybridpm.l12 = 1 (enable) / 0 (restore saved).
// Sequence after Linux drivers/pci/pcie/aspm.c (aspm_calc_l12_info, pcie_config_aspm_link, pcie_set_clkpm).
struct XpLink { IOPCIDevice *dev; uint8_t cap; uint32_t l1ss; };
static IOPCIDevice *xpFindPci(uint8_t bus, uint8_t devn, uint8_t fn) {
	IOPCIDevice *found = nullptr;
	OSIterator *it = IOService::getMatchingServices(IOService::serviceMatching("IOPCIDevice"));
	if (!it) return nullptr;
	while (auto *o = it->getNextObject()) {
		auto *d = OSDynamicCast(IOPCIDevice, o);
		if (d && d->getBusNumber() == bus && d->getDeviceNumber() == devn && d->getFunctionNumber() == fn) { found = d; break; }
	}
	it->release();
	return found;   // registry-owned and live for the device's lifetime; used immediately under the sysctl
}
static uint32_t xpExtCap(IOPCIDevice *d, uint16_t id) {   // manual walk of extended config space (0x100..0xFFF)
	uint32_t off = 0x100;
	for (int i = 0; i < 48 && off >= 0x100 && off < 0x1000; ++i) {
		const uint32_t h = d->configRead32(off);
		if (!h || h == 0xFFFFFFFFU) return 0;
		if ((h & 0xFFFF) == id) return off;
		off = (h >> 20) & 0xFFC;
	}
	return 0;
}
static bool xpLink(uint8_t bus, uint8_t devn, uint8_t fn, XpLink &l) {
	l = {}; l.dev = xpFindPci(bus, devn, fn);
	if (!l.dev || !l.dev->findPCICapability(kIOPCIPCIExpressCapability, &l.cap) || !l.cap) return false;
	l.l1ss = xpExtCap(l.dev, 0x1E);
	return true;
}
static char gXpL1ssText[2048];
static int xpL1ss SYSCTL_HANDLER_ARGS {
	if (proc_suser(req->p) != 0) return EPERM;
	size_t n = 0; gXpL1ssText[0] = 0;
	const uint8_t addrs[2][3] {{0, 6, 0}, {1, 0, 0}};
	for (auto &a : addrs) {
		XpLink l; int w;
		if (!xpLink(a[0], a[1], a[2], l)) w = snprintf(gXpL1ssText + n, sizeof(gXpL1ssText) - n, "%02x:%02x.%x not found / no PCIe cap\n", a[0], a[1], a[2]);
		else {
			auto *d = l.dev; const uint8_t c = l.cap;
			const uint32_t ltr = xpExtCap(d, 0x18);
			w = snprintf(gXpL1ssText + n, sizeof(gXpL1ssText) - n,
				"%02x:%02x.%x id %08x lnkcap %08x lnkctl %04x devcap2 %08x devctl2 %04x l1ss@%03x cap %08x ctl1 %08x ctl2 %08x ltr@%03x %08x\n",
				a[0], a[1], a[2], d->configRead32(0), d->configRead32(c + 0x0C), d->configRead16(c + 0x10),
				d->configRead32(c + 0x24), d->configRead16(c + 0x28), l.l1ss,
				l.l1ss ? d->configRead32(l.l1ss + 4) : 0, l.l1ss ? d->configRead32(l.l1ss + 8) : 0, l.l1ss ? d->configRead32(l.l1ss + 0xC) : 0,
				ltr, ltr ? d->configRead32(ltr + 4) : 0);
		}
		if (w > 0) n += (size_t)w;
	}
	return SYSCTL_OUT(req, gXpL1ssText, n + 1);
}
static int gXpL12 = 0, gXpL12Status = 0;   // status: 0 none, 1 enabled, 2 restored, negative = refused (reason)
static uint16_t gXpSavedLnk[2]; static uint32_t gXpSavedCtl1[2], gXpSavedCtl2[2]; static bool gXpSaved = false;
static uint32_t xpTpoUs(uint32_t cap) {   // T_POWER_ON from L1SS capability: scale [17:16] 2/10/100 us, value [23:19]
	static const uint32_t mult[4] {2, 10, 100, 0};
	return ((cap >> 19) & 0x1F) * mult[(cap >> 16) & 3];
}
static int xpL12Apply(bool on) {
	XpLink up, dn;
	if (!xpLink(0, 6, 0, up) || !xpLink(1, 0, 0, dn)) return -1;
	if (!up.l1ss || !dn.l1ss) return -2;
	IOPCIDevice *dv[2] {up.dev, dn.dev}; const uint8_t cp[2] {up.cap, dn.cap}; const uint32_t ls[2] {up.l1ss, dn.l1ss};
	auto setL1 = [&](int i, bool en) {   // LNKCTL ASPM control [1:0]: 2 = L1
		const uint16_t v = dv[i]->configRead16(cp[i] + 0x10);
		dv[i]->configWrite16(cp[i] + 0x10, (uint16_t)((v & ~3U) | (en ? 2U : 0U)));
	};
	if (!on) {
		if (!gXpSaved) return -3;
		setL1(1, false); setL1(0, false);                          // L1 off: downstream first
		for (int i = 1; i >= 0; --i) { dv[i]->configWrite32(ls[i] + 8, gXpSavedCtl1[i] & ~0xFU); dv[i]->configWrite32(ls[i] + 0xC, gXpSavedCtl2[i]); }
		for (int i = 0; i < 2; ++i) dv[i]->configWrite32(ls[i] + 8, gXpSavedCtl1[i]);   // original enables, upstream first
		for (int i = 0; i < 2; ++i) dv[i]->configWrite16(cp[i] + 0x10, gXpSavedLnk[i]);   // original LNKCTL (ASPM/CLKREQ), upstream first
		return 2;
	}
	const uint32_t capU = dv[0]->configRead32(ls[0] + 4), capD = dv[1]->configRead32(ls[1] + 4);
	// Both ends: ASPM L1.2 (bit 2) and L1.1 (bit 3), L1 PM substates (bit 4); LTR enabled (DEVCTL2 bit 10); clock PM (LNKCAP bit 18).
	if (!(capU & capD & (1U << 2)) || !(capU & capD & (1U << 4))) return -4;
	for (int i = 0; i < 2; ++i) {
		if (!(dv[i]->configRead16(cp[i] + 0x28) & (1U << 10))) return -5;
		if (!(dv[i]->configRead32(cp[i] + 0x0C) & (1U << 18))) return -6;
	}
	if (!gXpSaved) {
		for (int i = 0; i < 2; ++i) { gXpSavedLnk[i] = dv[i]->configRead16(cp[i] + 0x10); gXpSavedCtl1[i] = dv[i]->configRead32(ls[i] + 8); gXpSavedCtl2[i] = dv[i]->configRead32(ls[i] + 0xC); }
		gXpSaved = true;
	}
	const uint32_t cmrt = ((capU >> 8) & 0xFF) > ((capD >> 8) & 0xFF) ? ((capU >> 8) & 0xFF) : ((capD >> 8) & 0xFF);
	const uint32_t tpoCap = xpTpoUs(capU) >= xpTpoUs(capD) ? capU : capD, tpoUs = xpTpoUs(tpoCap);
	// LTR_L1.2_THRESHOLD = 2 us + Common_Mode_Restore_Time + T_POWER_ON, encoded as value[25:16] x 32^scale[31:29] ns.
	uint64_t ns = (uint64_t)(2 + cmrt + tpoUs) * 1000; uint32_t scale = 0;
	while (ns > 0x3FF && scale < 5) { ns = (ns + 31) / 32; ++scale; }
	const uint32_t thr = ((uint32_t)ns << 16) | (scale << 29);
	const uint32_t ctl2 = (((tpoCap >> 19) & 0x1F) << 3) | ((tpoCap >> 16) & 3);
	setL1(1, false); setL1(0, false);                              // ASPM L1 off: downstream, then upstream
	for (int i = 1; i >= 0; --i) dv[i]->configWrite32(ls[i] + 8, dv[i]->configRead32(ls[i] + 8) & ~0xFU);   // substate enables off
	for (int i = 0; i < 2; ++i) dv[i]->configWrite32(ls[i] + 0xC, ctl2);                                      // T_POWER_ON, both ports
	dv[0]->configWrite32(ls[0] + 8, (dv[0]->configRead32(ls[0] + 8) & ~0xFF00U) | (cmrt << 8));               // Common_Mode_Restore_Time, upstream
	for (int i = 0; i < 2; ++i) dv[i]->configWrite32(ls[i] + 8, (dv[i]->configRead32(ls[i] + 8) & ~0xE3FF0000U) | thr);   // threshold, both
	const uint32_t en = (1U << 2) | ((capU & capD & (1U << 3)) ? (1U << 3) : 0);   // ASPM L1.2 (+ L1.1 if both support it)
	for (int i = 0; i < 2; ++i) dv[i]->configWrite32(ls[i] + 8, dv[i]->configRead32(ls[i] + 8) | en);   // enables: upstream, then downstream
	for (int i = 0; i < 2; ++i) dv[i]->configWrite16(cp[i] + 0x10, (uint16_t)(dv[i]->configRead16(cp[i] + 0x10) | (1U << 8)));   // CLKREQ#
	setL1(0, true); setL1(1, true);                                // ASPM L1 on: upstream, then downstream
	return 1;
}
static int xpL12Ctl SYSCTL_HANDLER_ARGS {   // sudo sysctl -w debug.hybridpm.l12=1|0
	int v = gXpL12;
	int err = SYSCTL_OUT(req, &v, sizeof(v));
	if (err || !req->newptr) return err;
	if (proc_suser(req->p) != 0) return EPERM;
	if ((err = SYSCTL_IN(req, &v, sizeof(v)))) return err;
	if (v != 0 && v != 1) return EINVAL;
	gXpL12Status = xpL12Apply(v == 1);
	if (gXpL12Status > 0) gXpL12 = v;
	IOLog("HybridPM: NVMe link L1.2 %s -> status %d\n", v ? "enable" : "restore", gXpL12Status);
	return gXpL12Status > 0 ? 0 : EIO;
}
// ─── Local experiment: MSR_PKG_CST_CONFIG_CONTROL (0xE2) ────────────────────────────────────────────────────────
// Read-only: debug.hybridpm.e2 = per-CPU raw values. Explicit trigger: debug.hybridpm.pkglimit = N writes bits[3:0]
// on every CPU (0 C0/C1, 1 C2, 2 C3, 3 C6, 4 C7, 5 C7S, 6 C8, 7 C9, 8 C10). Refused if the CFG lock (bit 15) is set.
static uint64_t gXpE2[32]; static volatile int gXpE2Limit = -1; static volatile int gXpE2Locked = 0;
static void xpE2ReadOne(void *) { const int c = cpu_number(); if (c >= 0 && c < 32) gXpE2[c] = xpRdmsr(0xE2); }
static void xpE2WriteOne(void *) {
	const uint64_t v = xpRdmsr(0xE2);
	if (v & (1ULL << 15)) { gXpE2Locked = 1; return; }
	if (gXpE2Limit >= 0 && gXpE2Limit <= 8) xpWrmsr(0xE2, (v & ~0xFULL) | (uint64_t)gXpE2Limit);
}
static int xpE2 SYSCTL_HANDLER_ARGS {
	if (proc_suser(req->p) != 0) return EPERM;
	bzero(gXpE2, sizeof(gXpE2)); mp_rendezvous_no_intrs(xpE2ReadOne, nullptr);
	return SYSCTL_OUT(req, gXpE2, sizeof(gXpE2));
}
static int gXpPkgLimit = -1;
static int xpPkgLimitCtl SYSCTL_HANDLER_ARGS {   // sudo sysctl -w debug.hybridpm.pkglimit=N
	int v = gXpPkgLimit;
	int err = SYSCTL_OUT(req, &v, sizeof(v));
	if (err || !req->newptr) return err;
	if (proc_suser(req->p) != 0) return EPERM;
	if ((err = SYSCTL_IN(req, &v, sizeof(v)))) return err;
	if (v < 0 || v > 8) return EINVAL;
	gXpE2Locked = 0; gXpE2Limit = v; mp_rendezvous_no_intrs(xpE2WriteOne, nullptr);
	if (gXpE2Locked) return EPERM;
	gXpPkgLimit = v;
	IOLog("HybridPM: MSR 0xE2 package C-state limit -> %d\n", v);
	return 0;
}
// ─── Local experiment: raw package/core C-state residency counters (read only) ─────────────────────────────────
// debug.hybridpm.pkgres = uint64 {version 1, cpus, pkgTsc, PC2 0x60D, PC3 0x3F8, PC6 0x3F9, PC8 0x630, PC10 0x632,
// then per logical CPU 0..31: {tsc, CC6 0x3FD, CC7 0x3FE}}. Counters tick at the TSC rate; sample twice and divide
// deltas. Only MSRs Linux turbostat reads on RPL-P P- and E-cores (no PC7 0x3FA / PC9 0x631 on this part).
static uint64_t gXpRes[8 + 3 * 32]; static volatile int gXpResCpus = 0;
static void xpResOne(void *) {
	const int c = cpu_number();
	if (c < 0 || c >= 32) return;
	uint64_t *r = gXpRes + 8 + 3 * c;
	r[0] = __builtin_ia32_rdtsc(); r[1] = xpRdmsr(0x3FD); r[2] = xpRdmsr(0x3FE);
	if (c == 0) {
		gXpRes[2] = __builtin_ia32_rdtsc();
		gXpRes[3] = xpRdmsr(0x60D); gXpRes[4] = xpRdmsr(0x3F8); gXpRes[5] = xpRdmsr(0x3F9);
		gXpRes[6] = xpRdmsr(0x630); gXpRes[7] = xpRdmsr(0x632);
	}
	__sync_fetch_and_add(&gXpResCpus, 1);
}
static int xpPkgRes SYSCTL_HANDLER_ARGS {
	if (proc_suser(req->p) != 0) return EPERM;
	bzero(gXpRes, sizeof(gXpRes)); gXpResCpus = 0;
	mp_rendezvous_no_intrs(xpResOne, nullptr);
	gXpRes[0] = 1; gXpRes[1] = (uint64_t)gXpResCpus;
	return SYSCTL_OUT(req, gXpRes, sizeof(gXpRes));
}
// ─── Local experiment: PCH PMC readout (read only) ──────────────────────────────────────────────────────────────
// debug.hybridpm.pmc = uint32 {version 1, base, PM_CFG 0x1818, LTR_IGNORE 0x1B0C, SLP_S0 0x1098, PPFEAR 0x1D90/0x1D94,
// LTR show 0x1B50..0x1C08 (47 dwords), LPM status 0x170C (14), LPM live status 0x1764 (14), LPM_EN 0x179C}.
// Offsets: Linux intel_pmc_core adl_reg_map (RPL-P). PWRMBASE 0xFE000000 (Linux default; PNP0C02 reservation here).
static uint32_t gXpPmc[7 + 47 + 14 + 14 + 1];
static int xpPmc SYSCTL_HANDLER_ARGS {
	if (proc_suser(req->p) != 0) return EPERM;
	constexpr uint64_t base = 0xFE000000ULL;
	bzero(gXpPmc, sizeof(gXpPmc));
	IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(base, 0x2000, kIODirectionIn);
	if (!md) return ENOMEM;
	IOMemoryMap *mm = md->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
	if (!mm) { md->release(); return ENOMEM; }
	const auto va = mm->getVirtualAddress();
	auto rd = [&](uint32_t off) { return *reinterpret_cast<volatile uint32_t *>(va + off); };
	unsigned n = 0;
	gXpPmc[n++] = 1; gXpPmc[n++] = (uint32_t)base;
	gXpPmc[n++] = rd(0x1818); gXpPmc[n++] = rd(0x1B0C); gXpPmc[n++] = rd(0x1098);
	gXpPmc[n++] = rd(0x1D90); gXpPmc[n++] = rd(0x1D94);
	for (uint32_t o = 0x1B50; o <= 0x1C08; o += 4) gXpPmc[n++] = rd(o);
	for (uint32_t i = 0; i < 14; i++) gXpPmc[n++] = rd(0x170C + 4 * i);
	for (uint32_t i = 0; i < 14; i++) gXpPmc[n++] = rd(0x1764 + 4 * i);
	gXpPmc[n++] = rd(0x179C);
	mm->release(); md->release();
	return SYSCTL_OUT(req, gXpPmc, sizeof(gXpPmc));
}
// ─── Bluetooth reset switch (needs SSDT-BTCTL: \_SB.XBTO with BOFF / BON_ / BSTA) ─────────────────────────────
// debug.hybridpm.bt: -1 not managed (default, nothing is touched), 0 hold Bluetooth in reset, 1 release it.
// Boot-arg hpmbt=0|1 sets the initial choice and applies it when XBTO is published (see xpBtPublished).
// Once set, the choice is re-applied 3 s after every system wake (firmware POST releases the reset on resume).
// debug.hybridpm.bt_state (read only): 1 reset released (Bluetooth present), 0 held, -1 XBTO not found.
static volatile int gXpBtWant = -1; static int gXpBtLast = 0;
static thread_call_t gXpBtCall = nullptr; static IONotifier *gXpBtWake = nullptr;
static IOACPIPlatformDevice *xpBtDev() {
	OSDictionary *m = IOService::nameMatching("XBTO0000");
	if (!m) return nullptr;
	IOService *s = IOService::waitForMatchingService(m, 100 * 1000 * 1000ULL);   // 100 ms
	m->release();
	auto *d = OSDynamicCast(IOACPIPlatformDevice, s);
	if (!d && s) s->release();
	return d;   // retained
}
static int xpBtState() {
	IOACPIPlatformDevice *d = xpBtDev();
	if (!d) return -1;
	UInt32 v = 0xFF; const IOReturn r = d->evaluateInteger("BSTA", &v);
	d->release();
	return (r == kIOReturnSuccess && v <= 1) ? (int)v : -2;
}
static int xpBtApply(int want) {
	if (want != 0 && want != 1) return 0;
	IOACPIPlatformDevice *d = xpBtDev();
	if (!d) return -1;
	UInt32 v = 0; const IOReturn r = d->evaluateInteger(want ? "BON_" : "BOFF", &v);
	d->release();
	gXpBtLast = (r == kIOReturnSuccess && v == 1) ? 1 : -2;
	return gXpBtLast;
}
static void xpBtWakeApply(thread_call_param_t, thread_call_param_t) {
	const int want = gXpBtWant;
	if (want >= 0) IOLog("HybridPM: Bluetooth %s after wake -> %d\n", want ? "on" : "off", xpBtApply(want));
}
// hpmbt=0|1 boot-arg: apply the choice as soon as the XBTO ACPI device is published (platform start,
// before USB enumeration), so with hpmbt=0 the xHCI never sees the Bluetooth device or sends its LTR.
static IONotifier *gXpBtPublish = nullptr;
static bool xpBtPublished(void *, void *, IOService *, IONotifier *) {
	if (gXpBtWant >= 0 && gXpBtCall) thread_call_enter(gXpBtCall);
	return true;
}
static IOReturn xpBtPower(void *, void *, UInt32 type, IOService *, void *, vm_size_t) {
	if (type == kIOMessageSystemHasPoweredOn && gXpBtWant >= 0 && gXpBtCall) {
		uint64_t dl; clock_interval_to_deadline(3, kSecondScale, &dl);
		thread_call_enter_delayed(gXpBtCall, dl);
	}
	return kIOReturnSuccess;
}
static int xpBtCtl SYSCTL_HANDLER_ARGS {   // sudo sysctl -w debug.hybridpm.bt=0|1|-1
	int v = gXpBtWant;
	int err = SYSCTL_OUT(req, &v, sizeof(v));
	if (err || !req->newptr) return err;
	if (proc_suser(req->p) != 0) return EPERM;
	if ((err = SYSCTL_IN(req, &v, sizeof(v)))) return err;
	if (v < -1 || v > 1) return EINVAL;
	if (v >= 0) {
		const int r = xpBtApply(v);
		IOLog("HybridPM: Bluetooth %s -> %d\n", v ? "on" : "off", r);
		if (r != 1) return r == -1 ? ENODEV : EIO;
	}
	gXpBtWant = v;
	return 0;
}
static int xpBtStateCtl SYSCTL_HANDLER_ARGS {
	int v = xpBtState();
	return SYSCTL_OUT(req, &v, sizeof(v));
}
SYSCTL_NODE(_debug, OID_AUTO, hybridpm, CTLFLAG_RW, 0, "HybridPM (XE-PM)");
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, e2, CTLTYPE_OPAQUE | CTLFLAG_RD, nullptr, 0, xpE2, "S", "per-CPU MSR 0xE2 (root, read only)");
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, pkglimit, CTLTYPE_INT | CTLFLAG_RW, nullptr, 0, xpPkgLimitCtl, "I", "write MSR 0xE2[3:0] on all CPUs (root, explicit)");
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, pkgres, CTLTYPE_OPAQUE | CTLFLAG_RD, nullptr, 0, xpPkgRes, "S", "raw package/core C-state residency MSRs (root, read only)");
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, pmc, CTLTYPE_OPAQUE | CTLFLAG_RD, nullptr, 0, xpPmc, "S", "PCH PMC LTR / power gating readout (root, read only)");
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, bt, CTLTYPE_INT | CTLFLAG_RW, nullptr, 0, xpBtCtl, "I", "Bluetooth reset: -1 not managed, 0 off (held in reset), 1 on; re-applied after wake (root)");
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, bt_state, CTLTYPE_INT | CTLFLAG_RD, nullptr, 0, xpBtStateCtl, "I", "Bluetooth reset line: 1 released, 0 held, -1 SSDT-BTCTL missing");
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, l1ss, CTLTYPE_STRING | CTLFLAG_RD, nullptr, 0, xpL1ss, "A", "NVMe link L1SS report (root, read only)");
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, l12, CTLTYPE_INT | CTLFLAG_RW, nullptr, 0, xpL12Ctl, "I", "NVMe link L1.2 experiment: 1 enable, 0 restore (root)");
SYSCTL_INT(_debug_hybridpm, OID_AUTO, l12_status, CTLFLAG_RD, &gXpL12Status, 0, "last L1.2 result (1 on, 2 restored, <0 refused)");
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, sensors, CTLTYPE_OPAQUE | CTLFLAG_RD, nullptr, 0, xpSensors, "S", "temperatures and RAPL energy");
SYSCTL_INT(_debug_hybridpm, OID_AUTO, hwp, CTLFLAG_RW, &gXpHwp, 0, "HWP rescale on hybrid P-cores");
static int xpEppCtl SYSCTL_HANDLER_ARGS {   // sudo sysctl -w debug.hybridpm.epp=N (live): -1 = XCPM's, else 0..255
	int v = gXpEpp;
	int err = SYSCTL_OUT(req, &v, sizeof(v));
	if (err || !req->newptr) return err;
	if ((err = SYSCTL_IN(req, &v, sizeof(v)))) return err;
	// The value is shifted into bits 24-31 of IA32_HWP_REQUEST (0x774): anything outside -1..255 would set
	// reserved bits and the wrmsr would #GP, i.e. panic. The hpmepp boot argument is already clamped the same way.
	if (v < -1 || v > 255) return EINVAL;
	gXpEpp = v;
	return 0;
}
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, epp, CTLTYPE_INT | CTLFLAG_RW, nullptr, 0, xpEppCtl, "I", "EPP override: -1 = XCPM's, else 0..255 (write root)");
SYSCTL_INT(_debug_hybridpm, OID_AUTO, hwpauto, CTLFLAG_RW, &gXpAuto, 0, "1 = HWP desired 0 (autonomous clock)");
SYSCTL_UINT(_debug_hybridpm, OID_AUTO, pcore_hi, CTLFLAG_RD, (unsigned int *)&gXpPHi, 0, "P-core HWP highest used for the package request (0 = not yet seen)");
SYSCTL_UINT(_debug_hybridpm, OID_AUTO, pcore_turbo, CTLFLAG_RD, (unsigned int *)&gXpPTurbo, 0, "P-core 1-core turbo ratio used for the package request");
SYSCTL_INT(_debug_hybridpm, OID_AUTO, eet_off, CTLFLAG_RD, &gXpEet, 0, "");
static int xpCstCtl SYSCTL_HANDLER_ARGS {   // sudo sysctl -w debug.hybridpm.cst=0|1 (live)
	int v = gXpCst;
	int err = SYSCTL_OUT(req, &v, sizeof(v));
	if (err || !req->newptr) return err;
	if ((err = SYSCTL_IN(req, &v, sizeof(v)))) return err;
	gXpCstWant = v != 0;
	gXpCst = xpCstSet(gXpCstWant);
	return gXpCst >= 2 ? EIO : 0;
}
SYSCTL_PROC(_debug_hybridpm, OID_AUTO, cst, CTLTYPE_INT | CTLFLAG_RW, nullptr, 0, xpCstCtl, "I", "1 = C8/C10 on (write 0/1, root)");
SYSCTL_INT(_debug_hybridpm, OID_AUTO, d3, CTLFLAG_RD, &gXpD3, 0, "");
SYSCTL_INT(_debug_hybridpm, OID_AUTO, route, CTLFLAG_RD, &gXpRoute, 0, "1 = HWP route installed");
SYSCTL_INT(_debug_hybridpm, OID_AUTO, pl1_w, CTLFLAG_RD, &gXpPl1, 0, "requested PL1 (hpmpl1)");
SYSCTL_INT(_debug_hybridpm, OID_AUTO, pl1_set, CTLFLAG_RD, &gXpPl1Set, 0, "MCHBAR PL1 field after the write, -1 = locked");

void hpmInstall(KernelPatcher &patcher) {
	int pmw = 0;   // hpm=W: PL1 = W watts as well (the profile itself is on unless -nohpm)
	const bool pmVal = PE_parse_boot_argn("hpm", &pmw, sizeof(pmw));
	sysctl_register_oid(&sysctl__debug_hybridpm);           // the sensors are always there (menu-bar temperature tool)
	sysctl_register_oid(&sysctl__debug_hybridpm_sensors);
	sysctl_register_oid(&sysctl__debug_hybridpm_l1ss);
	sysctl_register_oid(&sysctl__debug_hybridpm_l12);
	sysctl_register_oid(&sysctl__debug_hybridpm_l12_status);
	sysctl_register_oid(&sysctl__debug_hybridpm_e2);
	sysctl_register_oid(&sysctl__debug_hybridpm_pkglimit);
	sysctl_register_oid(&sysctl__debug_hybridpm_pkgres);
	sysctl_register_oid(&sysctl__debug_hybridpm_pmc);
	sysctl_register_oid(&sysctl__debug_hybridpm_bt);
	sysctl_register_oid(&sysctl__debug_hybridpm_bt_state);
	gXpBtCall = thread_call_allocate(xpBtWakeApply, nullptr);
	gXpBtWake = registerPrioritySleepWakeInterest(xpBtPower, nullptr, nullptr);
	int bt = -1;
	if (PE_parse_boot_argn("hpmbt", &bt, sizeof(bt)) && (bt == 0 || bt == 1) && gXpBtCall) {
		gXpBtWant = bt;
		if (OSDictionary *m = IOService::nameMatching("XBTO0000")) {
			gXpBtPublish = IOService::addMatchingNotification(gIOFirstPublishNotification, m, xpBtPublished, nullptr);
			m->release();
		}
	}
	if (checkKernelArgument("-nohpm")) return;
	gXpOn = true;
	int e = 0;
	gXpEpp = (PE_parse_boot_argn("hpmepp", &e, sizeof(e)) && e >= 0 && e <= 255) ? e : 96;
	int au = 1;
	if (PE_parse_boot_argn("hpmauto", &au, sizeof(au))) gXpAuto = au != 0;
	int cw = 1;
	if (PE_parse_boot_argn("hpmcst", &cw, sizeof(cw))) gXpCstWant = cw != 0;
	int d3 = 0;
	if (PE_parse_boot_argn("hpmd3", &d3, sizeof(d3))) gXpD3Want = d3 != 0;
	int w = 0;
	if (PE_parse_boot_argn("hpmpl1", &w, sizeof(w)) && w >= 5 && w <= 64) gXpPl1 = w;
	else if (pmVal && pmw >= 5 && pmw <= 64) gXpPl1 = pmw;
	gXpCstPtr = patcher.solveSymbol(KernelPatcher::KernelID, "_xcpm_cstate_table");
	patcher.clearError();
	const mach_vm_address_t base = patcher.solveSymbol(KernelPatcher::KernelID, "_xcpm_enable_pstate_ctrs");
	patcher.clearError();
	if (base) {
		const mach_vm_address_t fn = base + 0x1190;
		static const uint8_t pro[] = {0x55, 0x48, 0x89, 0xE5, 0x53, 0x50, 0x89, 0xFB};   // push rbp; mov rbp,rsp; push rbx; push rax; mov ebx,edi
		static const uint8_t wr[] = {0x89, 0xF8, 0xC1, 0xEA, 0x18, 0xB9, 0x74, 0x07, 0x00, 0x00, 0x0F, 0x30};   // +0x168: ...; mov ecx,0x774; wrmsr
		auto *p = reinterpret_cast<const uint8_t *>(fn);
		bool ok = true;
		for (size_t i = 0; i < sizeof(pro); i++) if (p[i] != pro[i]) ok = false;
		for (size_t i = 0; i < sizeof(wr); i++) if (p[0x168 + i] != wr[i]) ok = false;
		if (ok) {
			gXpOrgSetMult = patcher.routeFunction(fn, reinterpret_cast<mach_vm_address_t>(xpSetMult), true);
			if (patcher.getError() != KernelPatcher::Error::NoError) { gXpOrgSetMult = 0; patcher.clearError(); }
		}
		gXpRoute = gXpOrgSetMult ? 1 : (ok ? 5 : 3);
	} else gXpRoute = 2;
	sysctl_register_oid(&sysctl__debug_hybridpm_hwp);
	sysctl_register_oid(&sysctl__debug_hybridpm_epp);
	sysctl_register_oid(&sysctl__debug_hybridpm_hwpauto);
	sysctl_register_oid(&sysctl__debug_hybridpm_pcore_hi);
	sysctl_register_oid(&sysctl__debug_hybridpm_pcore_turbo);
	sysctl_register_oid(&sysctl__debug_hybridpm_eet_off);
	sysctl_register_oid(&sysctl__debug_hybridpm_cst);
	sysctl_register_oid(&sysctl__debug_hybridpm_d3);
	sysctl_register_oid(&sysctl__debug_hybridpm_route);
	sysctl_register_oid(&sysctl__debug_hybridpm_pl1_w);
	sysctl_register_oid(&sysctl__debug_hybridpm_pl1_set);
	uint64_t dl;
	thread_call_t t20 = thread_call_allocate(xpApply, nullptr), t60 = thread_call_allocate(xpApply, nullptr);
	clock_interval_to_deadline(20, kSecondScale, &dl);
	if (t20) thread_call_enter_delayed(t20, dl);
	clock_interval_to_deadline(60, kSecondScale, &dl);
	if (t60) thread_call_enter_delayed(t60, dl);
	IOLog("HybridPM: HWP route %d, idle table %s, D3 %s, EPP %d; profile in 20 s\n", gXpRoute, gXpCstPtr ? "found" : "missing", gXpD3Want ? "on" : "off", gXpEpp);
}
