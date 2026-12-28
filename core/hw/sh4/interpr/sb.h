// The pipeline by the manual's rules (SH7750 hardware manual, 8.3): two instructions start in one clock when their groups allow it and neither waits for the other's result;
// a result is ready after the instruction's latency; FTRV holds the multiplier four clocks; a taken branch costs a clock more.  PIPE=0 in the environment: off.
struct sb_op { u8 n, m; u8 s[8], d[6], dl[6]; u8 issue, unit, kind; bool done; };
static sb_op *sb_tab; static u64 sb_ready[64], sb_t, sb_fe; static u32 sb_pc; static int sb_unit = CO; static bool sb_paired, sb_branch; static int sb_on = -1;
enum { SB_T = 48, SB_MAC = 49, SB_FPUL = 50, SB_PR = 51 };
static void sb_decode(u16 op, sb_op& o)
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
static int sb_count(u16 op, u32 pc)
{
	if (!sb_tab) sb_tab = (sb_op *)calloc(65536, sizeof(sb_op));
	sb_op& o = sb_tab[op]; if (!o.done) sb_decode(op, o);
	u64 t = sb_t;
	const bool pair = !sb_paired && sb_unit != CO && o.unit != CO && (sb_unit != o.unit || sb_unit == MT) && (pc == sb_pc + 2 || pc == sb_pc + 4 || pc == sb_pc - 2);
	if (!pair) t++;
	if (sb_branch && pc != sb_pc + 2) t++;           // a taken branch (the interpreter runs a delay slot before its branch)
	const u64 t1 = t;
	for (int i = 0; i < o.n; i++) if (sb_ready[o.s[i]] > t) t = sb_ready[o.s[i]];
	if (o.unit == FE && sb_fe > t) t = sb_fe;
	sb_paired = pair && t == t1;
	for (int i = 0; i < o.m; i++) sb_ready[o.d[i]] = t + o.dl[i];
	if (o.kind == 2) sb_fe = t + 4;
	const int used = (int)(t - sb_t) + (o.issue > 1 ? o.issue - 1 : 0); sb_t = t + (o.issue > 1 ? o.issue - 1 : 0);
	sb_branch = o.kind == 1;
	sb_unit = o.unit; sb_pc = pc;
	return used;
}
