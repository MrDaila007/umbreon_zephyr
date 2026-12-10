#pragma once

/* ─── Maneuver phases (control-thread state machine in control.c) ────────── */
/* Shared with debug_trace.c for phase names; values are not a wire format. */
enum mnv_phase {
	MNV_NONE = 0,
	/* stuck-escape (go_back) */
	MNV_BACK_WAIT_STOP,
	MNV_BACK_BRAKE,
	MNV_BACK_NEUTRAL,
	MNV_BACK_REVERSE,
	/* wrong-direction (go_back_long) */
	MNV_LONG_WAIT_STOP,
	MNV_LONG_BRAKE,
	MNV_LONG_NEUTRAL,
	MNV_LONG_REVERSE,
	MNV_LONG_FORWARD,
	/* wrong-direction burst (Danila-style) */
	MNV_BURST_STOP,
	MNV_BURST_PRE_STEER,
	MNV_BURST_FORWARD,
	MNV_PHASE_COUNT,
};
