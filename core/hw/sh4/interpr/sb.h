// The pipeline by the manual's rules (SH7750 hardware manual, 8.3) and what accucast measured on a console (docs/sh4-timing.md): two instructions start in one clock when their groups allow it and neither waits for the other's result;
// a result is ready after the instruction's latency; FTRV holds the multiplier four clocks; a taken branch costs a clock more.  PIPE=0 in the environment: off.
struct sb_op { u8 n, m; u8 s[8], d[6], dl[6]; u8 issue, unit, kind, lat; bool slot, always, store, done; };
static sb_op *sb_tab; static const sb_op *sb_last; static u64 sb_ready[64], sb_t, sb_fe, sb_brt; static u32 sb_pc, sb_brpc; static int sb_unit = CO, sb_branch; static bool sb_paired, sb_slot, sb_always; static int sb_on = -1;
enum { SB_T = 48, SB_MAC = 49, SB_FPUL = 50, SB_PR = 51 };
static void sb_registers(u16 op, sb_op& o);
static void sb_decode(u16 op, sb_op& o)
{
	sb_registers(op, o);
	const int h = op >> 12, n = (op >> 8) & 15, l = op & 15;
	// Branches: clocks to the target, a delay slot or not, always taken or not
	const bool condition = h == 8;                                                            // BT, BF, BT/S, BF/S
	const bool byRegister = (op & 0xf0df) == 0x0003 || (op & 0xf0df) == 0x400b || op == 0x000b || op == 0x002b;   // BRAF, BSRF, JMP, JSR, RTS, RTE
	if (op == 0x002b) o.kind = 1;
	o.lat = byRegister ? 3 : 2; o.slot = !condition || n >= 13; o.always = !condition;
	o.store = h == 15 && (l == 7 || l == 10 || l == 11);
	if (op == 0x0048 || op == 0x0058) o.issue = 3;                                            // CLRS, SETS: measured
	if (o.issue == 0) o.issue = 1;
}
static void sb_registers(u16 op, sb_op& o)
{
	const sh4_opcodelistentry *e = OpDesc[op]; const int n = (op >> 8) & 15, m = (op >> 4) & 15, l = op & 15, h = op >> 12, L = e->LatencyCycles;
	o.n = o.m = 0; o.issue = e->IssueCycles; o.unit = e->unit; o.kind = 0; o.done = true;
	auto S = [&](int r) { o.s[o.n++] = r; }; auto D = [&](int r, int lat) { o.d[o.m] = r; o.dl[o.m++] = lat; };
	switch (h) {
	case 0: if (l >= 4 && l <= 6) { S(n); S(m); S(0); } else if (l >= 12 && l <= 14) { S(m); S(0); D(n, 2); } else if (l == 7) { S(n); S(m); D(SB_MAC, 4); }
		else if ((op & 0xff) == 0x1a || (op & 0xff) == 0x0a) { S(SB_MAC); D(n, 3); } else if ((op & 0xff) == 0x5a) { S(SB_FPUL); D(n, 3); } else if ((op & 0xff) == 0x29) { S(SB_T); D(n, 1); }
		else if ((op & 0xff) == 0xc3) { S(n); S(0); } else if (l == 3) { S(n); if ((op & 0xff) == 0x23 || (op & 0xff) == 0x03) o.kind = 1; }
		else if (op == 0x000b) { S(SB_PR); o.kind = 1; } else if (l == 2) D(n, 2); else if (op == 8 || op == 0x18) D(SB_T, 1); break;
	case 1: S(n); S(m); break;
	case 2: S(n); S(m); if (l <= 2) ; else if (l >= 4 && l <= 6) D(n, 1); else if (l == 8 || l == 12 || l == 7) D(SB_T, 1); else if (l >= 14) D(SB_MAC, 4); else D(n, 1); break;
	case 3: S(n); S(m); if (l == 0 || l == 2 || l == 3 || l == 6 || l == 7) D(SB_T, 1); else if (l == 5 || l == 13) D(SB_MAC, 4); else { if (l == 4 || l == 10 || l == 14) S(SB_T); D(n, 1); if (l == 4 || l == 10 || l == 14 || l == 11 || l == 15) D(SB_T, 1); } break;
	case 4: S(n); if (l == 12 || l == 13) { S(m); D(n, 1); } else if (l == 0) { D(n, 1); D(SB_T, 1); } else if (l == 1 || l == 5 || l == 4) { if (op & 0x20) S(SB_T); if (l == 1 && m == 1) D(SB_T, 1); else if (l == 5 && m == 1) D(SB_T, 1); else { D(n, 1); D(SB_T, 1); } }
		else if (l == 8 || l == 9) D(n, 1); else if (l == 11) { o.kind = 1; if (m == 0) D(SB_PR, 3); } else if (l == 10) D(m == 5 ? SB_FPUL : m == 2 ? SB_PR : SB_MAC, m == 5 ? 1 : 3);
		else if (l == 2) { S(m == 5 ? SB_FPUL : m == 2 ? SB_PR : SB_MAC); D(n, 1); } else if (l == 6) { D(n, 1); D(m == 5 ? SB_FPUL : m == 2 ? SB_PR : SB_MAC, 2); } break;
	case 5: S(m); D(n, 2); break;
	case 6: S(m); if (l <= 2) D(n, 2); else if (l >= 4 && l <= 6) { D(m, 1); D(n, 2); } else if (l == 3) D(n, 0); else { if (l == 10) { S(SB_T); D(SB_T, 1); } D(n, 1); } break;
	case 7: S(n); D(n, 1); break;
	case 8: if (n == 0 || n == 1) { S(m); S(0); } else if (n == 4 || n == 5) { S(m); D(0, 2); } else if (n == 8) { S(0); D(SB_T, 1); } else { S(SB_T); o.kind = 1; } break;
	case 9: case 13: D(n, 2); break;
	case 10: o.kind = 1; break;
	case 11: o.kind = 1; D(SB_PR, 3); break;
	case 12: if (n < 3) S(0); else if (n == 8) { S(0); D(SB_T, 1); } else if (n >= 9 && n <= 11) { S(0); D(0, 1); } else if (n >= 4 && n <= 7) D(0, n == 7 ? 1 : 2); break;
	case 14: D(n, 1); break;
	case 15: {
		const int fn = 16 + n, fm = 16 + m;
		if (l <= 3) { S(fn); S(fm); D(fn, L); } else if (l == 4 || l == 5) { S(fn); S(fm); D(SB_T, 2); } else if (l == 6) { S(m); S(0); D(fn, 2); } else if (l == 7) { S(n); S(0); S(fm); }
		else if (l == 8) { S(m); D(fn, 2); } else if (l == 9) { S(m); D(m, 1); D(fn, 2); } else if (l == 10) { S(n); S(fm); } else if (l == 11) { S(n); S(fm); D(n, 1); } else if (l == 12) { S(fm); D(fn, 0); }
		else if (l == 14) { S(16); S(fm); S(fn); D(fn, L); }
		else if (l == 13) switch (m) {
			case 0: S(SB_FPUL); D(fn, 0); break; case 1: S(fn); D(SB_FPUL, 0); break; case 2: S(SB_FPUL); D(fn, 4); break; case 3: S(fn); D(SB_FPUL, 4); break; case 4: case 5: S(fn); D(fn, L); break; case 6: S(fn); D(fn, 12); break;
			case 8: case 9: D(fn, 0); break; case 14: { int a = 16 + (n & 12), b = 16 + (n & 3) * 4; for (int i = 0; i < 4; i++) { S(a + i); S(b + i); } D(a + 3, 5); break; }
			case 15: if ((n & 3) == 1) { int a = 16 + (n & 12); for (int i = 0; i < 4; i++) { S(a + i); D(a + i, i < 2 ? 5 : i + 4); } o.kind = 2; } break; }
		break; }
	}
}
// The clock the instruction issues in, from the clock now is (that of the last one, moved on by whatever held it)
static u64 sb_issue(u16 op, u32 pc, u64 now)
{
	if (!sb_tab) sb_tab = (sb_op *)calloc(65536, sizeof(sb_op));
	sb_op& o = sb_tab[op]; if (!o.done) sb_decode(op, o);
	u64 t = now;
	const bool next = pc == sb_pc + 2;
	bool pair = next && !sb_paired && now == sb_t && sb_unit != CO && o.unit != CO && (sb_unit != o.unit || sb_unit == MT);
	bool alone = false;
	if (sb_branch != 0 && !next && !(sb_slot && pc == sb_brpc + 4 && !sb_always))
	{
		// A taken branch: its target issues two or three clocks after it.  A target in the second half of a 32-bit word issues alone.
		pair = false;
		alone = (pc & 2) != 0;
		if (!sb_slot && pc == sb_brpc + 4)
			// BT or BF over one instruction: that one is dropped instead
			t = std::max(t, sb_brt + 1);
		else
			t = std::max(t + 1, sb_brt + sb_branch);
		sb_branch = 0;
	}
	else
	{
		if (!pair)
			t++;
		if (sb_branch != 0 && !(sb_slot && pc == sb_brpc + 2))
			sb_branch = 0;
	}
	const u64 t1 = t;
	auto ready = [&t](u64 r) { if (r > t && r < t + 64) t = r; };
	for (int i = 0; i < o.n; i++) ready(sb_ready[o.s[i]] - (o.store && o.s[i] >= 16 && o.s[i] < 48 ? 1 : 0));
	for (int i = 0; i < o.m; i++) if (o.d[i] >= 16 && o.d[i] < 48) ready(sb_ready[o.d[i]] - 2);
	if (o.unit == FE) ready(sb_fe);
	pair = pair && t == t1;
	sb_paired = pair || alone;
	for (int i = 0; i < o.m; i++) sb_ready[o.d[i]] = t + o.dl[i];
	if (o.kind == 2) sb_fe = t + 4;
	if (o.kind == 1)
	{
		sb_brt = t; sb_brpc = pc; sb_branch = o.lat;
		sb_slot = o.slot; sb_always = o.always;
	}
	sb_unit = o.unit; sb_pc = pc; sb_last = &o;
	return t;
}
// The instruction has been carried out: waited is how long the bus held it
static u64 sb_done(u64 t, int waited)
{
	const sb_op& o = *sb_last;
	if (waited > 0)
		for (int i = 0; i < o.m; i++) if (o.dl[i] > 0) sb_ready[o.d[i]] += waited;
	t += waited + (o.issue > 1 ? o.issue - 1 : 0);
	sb_t = t;
	return t;
}
