// ============================================================================
//  Pulsar VCO (wavetable)  -  program card for the Music Thing Modular
//                             Workshop System Computer (RP2040), ComputerCard.h
//
//  Pulsar synthesis (Curtis Roads, "Microsound", pp. 137-157):
//  a short grain ("pulsaret") is restarted once per fundamental period and
//  followed by silence. The pulsaret speed ("formant") sets the timbre
//  independently of the pitch ("fundamental").
//
//  The pulsaret is read from WAVETABLES stored in flash (64 frames x 256
//  samples each, converted from wavetables/*.wav at build time by
//  tools/wav2table.py). Table 0 is always the built-in sine > tri > saw morph;
//  tables 1..N are your WAV files in file-name order.
//
//  CONTROLS (Z switch selects what Main / X / Y do)
//  --------------------------------------------------------------------------
//             |   Z UP            |   Z DOWN          |   Z MIDDLE
//   ----------+-------------------+-------------------+----------------------
//   Main      | Octave  C0 .. C5  | Fine tune, 12 st  | Masked pulsarets (0..N)
//   X         | WAVE: position in | TABLE: select the | Window: rect / attack /
//             | table (frame scan)| wavetable (0..N)  |         decay / gauss
//   Y         | Formant 5..22 kHz | Formant (same)    | Mask range N (0..99)
//
//  Pitch   = octave (C0..C5) + fine tune (+-6 semitones) + CV1 (1 V/Oct)
//  Formant = Y knob (5 Hz .. 22 kHz, exponential) + CV2 (bidirectional, 1 V/Oct)
//
//  Wave position scans smoothly (frame interpolation) through the 64 frames of
//  the selected table; for table 0 it morphs sine > triangle > saw. A table
//  change is latched at the start of the next pulsaret so it never clicks.
//
//  Masking: pulsarets are grouped in runs of N. In every run exactly M of the
//  N pulsarets are masked, at RANDOM positions. Audio Out 1 plays the
//  un-masked pulsarets, Audio Out 2 plays the masked ones (inverse mask).
//
//  Audio In 1  : 0..+5 V offset added to the WAVE position (0 V = no offset)
//  Audio In 2  : 0..+5 V offset added to the MASK count   (0 V = no offset)
//                Negative voltages and an unpatched jack give no offset
//                (small dead zone), so nothing changes until you patch a signal.
//  Pulse In 1  : each pulse steps to the NEXT wavetable (0..N, then wraps to 0)
//  Audio Out 1 : pulsar VCO
//  Audio Out 2 : pulsar VCO with inverse mask
//  LED 0 / 1   : output level of Audio Out 1 / 2
//  LED 2 / 3   : pulsaret fired on Out 1 / Out 2
//  LED 4       : a knob is "locked" waiting for pickup
//  LED 5       : lit for 0.8 s after every pulse received at Pulse In 1
//
//  Knob pickup: after a switch change, a knob only takes over its (new)
//  parameter once it reaches the stored value, so the sound never jumps.
//  All parameters stay active while their page is not selected.
//
//  REAL-TIME RULES
//  ProcessSample() runs at 48 kHz from RAM: integer / fixed-point only, no
//  float, no 64-bit maths, no division, no heap. Floating point is used ONLY in
//  the constructor to build the small lookup tables.
// ============================================================================

#include "ComputerCard.h"
#include "wavetables.h"      // generated: WT_NUM_TABLES, WT_FRAMES, WT_FRAME_LEN, wt_data
#include <cmath>
#include <cstdint>

static_assert(WT_FRAMES == 64 && WT_FRAME_LEN == 256, "wavetable geometry is fixed at 64 x 256");

// ---- Build-time options -----------------------------------------------------
// 1: fine tune is +-6 semitones around the octave's C (centre = exact C)
// 0: fine tune is 0..+12 semitones above the octave's C
#ifndef FINE_TUNE_BIPOLAR
#define FINE_TUNE_BIPOLAR 1
#endif
// Q12-octaves per CV count for CV2 (12 = 1 V/Oct, assuming +-2048 ~ +-6 V)
#ifndef CV2_Q12_PER_COUNT
#define CV2_Q12_PER_COUNT 12
#endif
// Wave-position knob value after boot when not on the page that sets it
#ifndef DEFAULT_WAVE_POS
#define DEFAULT_WAVE_POS 0
#endif

#define FORCE_INLINE inline __attribute__((always_inline))

namespace
{
	constexpr uint32_t BASE_INC_C0   = 1463116u;  // C0 = 16.3516 Hz   : f * 2^32 / 48000
	constexpr uint32_t BASE_INC_5HZ  = 447392u;   // 5 Hz              : f * 2^32 / 48000
	constexpr int32_t  PMAX_FUND_Q12 = 42573;     // log2(22000/16.3516) octaves, Q12
	constexpr int32_t  PMAX_FORM_Q12 = 49575;     // log2(22000/5)       octaves, Q12
	constexpr int32_t  CV_TO_Q12     = 12;        // 4096 / 341.33 counts per octave (1 V/Oct)

	constexpr int32_t  NUM_TABLES     = WT_NUM_TABLES + 1;   // + built-in table 0

	constexpr int32_t  PICKUP_WINDOW  = 40;       // knob pickup tolerance (of 4095)
	constexpr int      SWITCH_DEBOUNCE = 480;     // samples (10 ms); rides over Up<->Down transit
	constexpr int32_t  OCT_HYST       = 24;       // octave-step hysteresis (knob counts)
	constexpr int32_t  TABLE_HYST     = 500;      // table-step hysteresis (of 4096 per cell)
	constexpr int32_t  FINE_DEADZONE  = 24;       // knob counts around centre = exact C

	// Audio In 1 / 2 used as 0..5 V offsets. +-2048 counts ~ +-6 V -> 5 V ~ 1707 counts.
	constexpr int32_t  AIN_5V_COUNTS  = 1707;
	constexpr int32_t  AIN_DEADZONE   = 30;       // ~90 mV: unpatched / noisy jack = no offset
	// counts above the dead zone -> 0..4095 (Q10 multiplier)
	constexpr int32_t  AIN_SCALE_Q10  = (4095 * 1024 + (AIN_5V_COUNTS - AIN_DEADZONE) / 2)
	                                    / (AIN_5V_COUNTS - AIN_DEADZONE);

	constexpr int32_t  PULSE_LED_SAMPLES = 38400; // 0.8 s at 48 kHz

	// parameter slots (raw 0..4095 knob values)
	enum { P_OCT = 0, P_FINE, P_WAVE, P_TABLE, P_FORM, P_MASK, P_WIN, P_RANGE, P_COUNT };

	// pages: 0 = Z up, 1 = Z down, 2 = Z middle.  [page][knob Main, X, Y]
	constexpr int8_t PAGE_PARAM[3][3] = {
		{ P_OCT,  P_WAVE,  P_FORM  },
		{ P_FINE, P_TABLE, P_FORM  },
		{ P_MASK, P_WIN,   P_RANGE },
	};
}

class PulsarVCO : public ComputerCard
{
	// ---- Lookup tables (built once in the constructor, live in RAM) ---------
	int16_t  sineTab[513];   // Q15 sine, 512 + 1 guard point
	uint16_t gaussTab[257];  // Q15 gaussian window, 256 + 1 guard point
	uint32_t exp2Tab[257];   // Q16 2^(i/256), 256 + 1 guard point

	// ---- Oscillator state ---------------------------------------------------
	uint32_t phF = 0;        // fundamental phase accumulator
	uint32_t phP = 0;        // pulsaret phase accumulator
	bool     active = false; // pulsaret currently playing
	bool     masked = false; // current pulsaret routed to Out 2
	bool     trig = false;   // fundamental wrapped on this sample
	int32_t  curTable = 0;   // table used by the current pulsaret (latched at trigger)

	// per-sample wave position (set in ProcessSample, used in Render)
	int32_t  bSeg = 0, bFrac = 0;                 // built-in morph
	uint32_t wFrame0 = 0, wFrame1 = 0;            // wavetable frames
	int32_t  wBlend = 0;                          // 0..4096 between frame0 and frame1

	// ---- Random masking state ------------------------------------------------
	uint32_t rng = 0x1234ABCDu;
	uint32_t groupLeft = 0;  // pulsarets left in the current group
	uint32_t groupMask = 0;  // masks still to place in the current group

	// ---- Parameters with knob pickup ----------------------------------------
	int16_t val[P_COUNT];
	bool    locked[P_COUNT];
	int8_t  lastSign[P_COUNT];
	int     page = 0;
	int     pendingPage = 0;
	int     swCount = 0;
	bool    inited = false;
	int32_t octIdx = 2;
	int32_t tableIdx = 0;    // table that will be used by the next pulsaret
	int32_t knobCell = 0;    // table cell last selected by the Z-down X knob
	bool    prevPulse = false;
	int32_t ledPulse = 0;    // samples left on the pulse LED
	int32_t sOffWave = 0, sOffMask = 0;   // smoothed audio-in offsets (0..4095 <<8)

	// smoothed knobs (<<8)
	int32_t sFine = 0, sForm = 0;

	// LED state
	int32_t  peak[2] = {0, 0};
	int32_t  flash[2] = {0, 0};
	uint32_t ledDiv = 0;

public:
	PulsarVCO()
	{
		for (int i = 0; i < 513; i++)
			sineTab[i] = (int16_t)lroundf(32767.0f * sinf(6.28318530718f * (float)i / 512.0f));

		for (int i = 0; i < 257; i++)
		{
			float x = ((float)i / 256.0f - 0.5f) / 0.15f;  // sigma = 0.15 of the pulsaret
			gaussTab[i] = (uint16_t)lroundf(32768.0f * expf(-0.5f * x * x));
		}

		for (int i = 0; i < 257; i++)
			exp2Tab[i] = (uint32_t)lroundf(65536.0f * exp2f((float)i / 256.0f));

		// defaults for parameters that are not on the page selected at boot
		for (int i = 0; i < P_COUNT; i++) { val[i] = 0; locked[i] = false; lastSign[i] = 1; }
		val[P_OCT]  = 1400;   // C2
		val[P_FINE] = 2048;   // exact C
		val[P_WAVE] = DEFAULT_WAVE_POS;
		val[P_FORM] = 2800;
	}

	// Defined out-of-class so it can be placed in RAM (.time_critical) while the
	// big wavetable stays in flash.
	virtual void ProcessSample() override;

private:
	static FORCE_INLINE int SwitchToPage(Switch sw)
	{
		return (sw == Switch::Up) ? 0 : (sw == Switch::Down ? 1 : 2);
	}

	// ---- Page change: lock the knobs until they pick up stored values --------
	void EnterPage(int newPage, const int32_t* knobs)
	{
		page = newPage;
		for (int i = 0; i < 3; i++)
		{
			const int idx = PAGE_PARAM[page][i];
			const int32_t d  = knobs[i] - (int32_t)val[idx];
			const int32_t ad = d < 0 ? -d : d;
			locked[idx]   = (ad > PICKUP_WINDOW);
			lastSign[idx] = (d >= 0) ? 1 : -1;
		}
	}

	FORCE_INLINE void Track(int idx, int32_t k)
	{
		if (locked[idx])
		{
			const int32_t d  = k - (int32_t)val[idx];
			const int32_t ad = d < 0 ? -d : d;
			const int8_t  s  = (d >= 0) ? 1 : -1;
			if (ad <= PICKUP_WINDOW || s != lastSign[idx]) locked[idx] = false;  // picked up / crossed
			else lastSign[idx] = s;
		}
		if (!locked[idx]) val[idx] = (int16_t)k;
	}

	// ---- Q12 octaves above base -> 32-bit phase increment ----------------------
	FORCE_INLINE uint32_t Q12ToInc(int32_t p, uint32_t base, int32_t pmax) const
	{
		if (p < 0) p = 0;
		if (p > pmax) p = pmax;
		const uint32_t oct = (uint32_t)p >> 12;
		const uint32_t fr  = (uint32_t)p & 4095u;
		const uint32_t i   = fr >> 4;
		const uint32_t f   = fr & 15u;
		const uint32_t t0  = exp2Tab[i];
		const uint32_t t1  = exp2Tab[i + 1];
		const uint32_t mant = t0 + (((t1 - t0) * f) >> 4);        // Q16, 1.0 .. 2.0
		// (base/64 * mant) >> 10  ==  base * mant / 65536, with no overflow
		return ((((base >> 6) * mant) >> 10)) << oct;
	}

	// ---- built-in single-cycle waveforms, phase = 32-bit, result = Q15 ---------
	FORCE_INLINE int32_t Sine(uint32_t ph) const
	{
		const uint32_t idx = ph >> 23;                       // 0..511
		const int32_t  fr  = (int32_t)((ph >> 7) & 0xFFFFu); // 16-bit fraction
		const int32_t  s0  = sineTab[idx];
		const int32_t  s1  = sineTab[idx + 1];
		return s0 + (((s1 - s0) * fr) >> 16);
	}

	static FORCE_INLINE int32_t Tri(uint32_t ph)
	{
		const int32_t x = (int32_t)(ph >> 16);               // 0..65535
		int32_t v;
		if (x < 16384)      v = 2 * x;                       // 0 -> +1
		else if (x < 49152) v = 65534 - 2 * x;               // +1 -> -1
		else                v = 2 * x - 131070;              // -1 -> 0
		return v > 32767 ? 32767 : (v < -32767 ? -32767 : v);
	}

	static FORCE_INLINE int32_t Saw(uint32_t ph)
	{
		return (int32_t)(int16_t)(ph >> 16);                 // 0 -> +1, jump, -1 -> 0
	}

	// ---- wavetable read: interpolate inside two frames, then between frames -----
	FORCE_INLINE int32_t WaveTable(int32_t tbl, uint32_t ph) const
	{
		const int16_t* t = &wt_data[tbl - 1][0];
		const int16_t* A = t + wFrame0 * WT_FRAME_LEN;
		const int16_t* B = t + wFrame1 * WT_FRAME_LEN;
		const uint32_t i0 = ph >> 24;                        // 0..255
		const uint32_t i1 = (i0 + 1) & 255u;                 // cyclic table
		const int32_t  fr = (int32_t)((ph >> 9) & 0x7FFFu);  // 15-bit fraction
		const int32_t a0 = A[i0], a1 = A[i1];
		const int32_t b0 = B[i0], b1 = B[i1];
		const int32_t a = a0 + (((a1 - a0) * fr) >> 15);
		const int32_t b = b0 + (((b1 - b0) * fr) >> 15);
		return a + (((b - a) * wBlend) >> 12);
	}

	// ---- window, Q15 (0..32768) ------------------------------------------------
	FORCE_INLINE int32_t Window(uint32_t sel, uint32_t ph) const
	{
		const uint32_t w16 = ph >> 16;
		switch (sel)
		{
			case 0:  return 32768;                              // rectangular
			case 1:  return (int32_t)(w16 >> 1);                // linear attack
			case 2:  return 32767 - (int32_t)(w16 >> 1);        // linear decay
			default:
			{
				const uint32_t i = w16 >> 8;                    // gaussian
				const int32_t  f = (int32_t)(w16 & 255u);
				const int32_t  g0 = gaussTab[i], g1 = gaussTab[i + 1];
				return g0 + (((g1 - g0) * f) >> 8);
			}
		}
	}

	// ---- random mask: exactly M of every N pulsarets, random positions ----------
	// (selection sampling: P(mask) = masksLeft / pulsaretsLeft; no division)
	FORCE_INLINE bool NextMask(uint32_t N, uint32_t M)
	{
		if (N == 0) { groupLeft = 0; return false; }
		if (groupLeft == 0) { groupLeft = N; groupMask = M; }
		rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;             // xorshift32
		const uint32_t r16 = rng >> 16;
		const bool mk = ((r16 * groupLeft) >> 16) < groupMask;
		groupLeft--;
		if (mk) groupMask--;
		return mk;
	}

	// ---- render one oscillator sample (-2048..2047) ------------------------------
	FORCE_INLINE int32_t Render(uint32_t incF, uint32_t incP, uint32_t win,
	                            uint32_t maskN, uint32_t maskM)
	{
		trig = false;
		const uint32_t prevF = phF;
		phF += incF;

		if (phF < prevF)
		{
			// fundamental period elapsed: restart pulsaret (hard-sync style)
			trig     = true;
			phP      = 0;
			active   = true;
			curTable = tableIdx;                             // table change only at a grain start
			masked   = NextMask(maskN, maskM);
		}
		else if (active)
		{
			const uint32_t prevP = phP;
			phP += incP;
			if (phP < prevP) active = false;                 // pulsaret finished -> silence
		}

		if (!active) return 0;

		const uint32_t p = phP;
		int32_t s;
		if (curTable == 0)
		{
			int32_t a, b;
			if (bSeg == 0) { a = Sine(p); b = Tri(p); }
			else           { a = Tri(p);  b = Saw(p); }
			s = (a * (4096 - bFrac) + b * bFrac) >> 12;      // sine>tri>saw crossfade, Q15
		}
		else
		{
			s = WaveTable(curTable, p);
		}

		s = (s * Window(win, p)) >> 15;                      // apply window
		s >>= 4;                                             // Q15 -> 12 bit
		if (s > 2047) s = 2047;
		if (s < -2048) s = -2048;
		return s;
	}
};

// ============================================================================
//  The 48 kHz audio callback. Placed in RAM (".time_critical") so the wavetable
//  reads from flash never contend with instruction fetches.
// ============================================================================
void __attribute__((section(".time_critical.pulsar_process"))) PulsarVCO::ProcessSample()
{
	const int32_t knobs[3] = { KnobVal(Knob::Main), KnobVal(Knob::X), KnobVal(Knob::Y) };

	// ---- first-call initialisation --------------------------------------
	if (!inited)
	{
		inited = true;
		page = pendingPage = SwitchToPage(SwitchVal());
		for (int i = 0; i < 3; i++) val[PAGE_PARAM[page][i]] = (int16_t)knobs[i];
		sFine = ((int32_t)val[P_FINE]) << 8;
		sForm = ((int32_t)val[P_FORM]) << 8;
		octIdx = ((int32_t)val[P_OCT] * 96) >> 16;
		if (octIdx > 5) octIdx = 5;
		tableIdx = curTable = knobCell = (((int32_t)val[P_TABLE] * NUM_TABLES) >> 12);
	}

	// ---- page selection (debounced) -------------------------------------
	const int wantPage = SwitchToPage(SwitchVal());
	if (wantPage != page)
	{
		if (wantPage != pendingPage) { pendingPage = wantPage; swCount = 0; }
		if (++swCount > SWITCH_DEBOUNCE) { swCount = 0; EnterPage(wantPage, knobs); }
	}
	else { pendingPage = page; swCount = 0; }

	// ---- knob tracking with pickup --------------------------------------
	bool anyLocked = false;
	for (int i = 0; i < 3; i++)
	{
		const int idx = PAGE_PARAM[page][i];
		Track(idx, knobs[i]);
		anyLocked |= locked[idx];
	}

	// ---- octave (stepped, with hysteresis): 6 steps C0 .. C5 -------------
	{
		const int32_t k = val[P_OCT];
		if (k < octIdx * 683 - OCT_HYST || k > (octIdx + 1) * 683 + OCT_HYST)
		{
			octIdx = (k * 96) >> 16;                     // k / 682.67
			if (octIdx > 5) octIdx = 5;
		}
	}

	// ---- table select: knob (stepped, with hysteresis) and pulse-in step ----
	// A change of the knob cell selects that table; each pulse then advances
	// from wherever we are. Either way it is applied at the next grain start.
	{
		const int32_t kt   = (int32_t)val[P_TABLE] * NUM_TABLES;
		const int32_t cand = kt >> 12;                   // 0 .. NUM_TABLES-1
		if (cand != knobCell)
		{
			const int32_t fr = kt & 4095;                // position inside the new cell
			const bool far = (cand > knobCell + 1) || (cand < knobCell - 1);
			if (far || (cand > knobCell ? fr >= TABLE_HYST : fr <= 4095 - TABLE_HYST))
			{
				knobCell = cand;
				tableIdx = cand;
			}
		}

		const bool pulse = PulseIn1();
		if (pulse && !prevPulse)                         // rising edge
		{
			tableIdx = (tableIdx + 1 >= NUM_TABLES) ? 0 : tableIdx + 1;
			ledPulse = PULSE_LED_SAMPLES;
		}
		prevPulse = pulse;
		if (ledPulse > 0) ledPulse--;
	}

	// ---- Audio In 1 / 2: 0..5 V offsets (unpatched or negative = 0) ---------
	{
		int32_t a1 = (int32_t)AudioIn1() - AIN_DEADZONE;
		int32_t a2 = (int32_t)AudioIn2() - AIN_DEADZONE;
		a1 = a1 > 0 ? (a1 * AIN_SCALE_Q10) >> 10 : 0;
		a2 = a2 > 0 ? (a2 * AIN_SCALE_Q10) >> 10 : 0;
		if (a1 > 4095) a1 = 4095;
		if (a2 > 4095) a2 = 4095;
		sOffWave += ((a1 << 8) - sOffWave) >> 3;         // light smoothing against noise
		sOffMask += ((a2 << 8) - sOffMask) >> 3;
	}

	// ---- fine tune (Q12 octaves) -----------------------------------------
	sFine += ((((int32_t)val[P_FINE]) << 8) - sFine) >> 5;
	int32_t fineQ12;
#if FINE_TUNE_BIPOLAR
	{
		int32_t d = sFine - (2048 << 8);                 // centre, <<8
		const int32_t dz = FINE_DEADZONE << 8;
		if (d > dz) d -= dz; else if (d < -dz) d += dz; else d = 0;
		fineQ12 = (d * 1036) >> 18;                      // +-2024*256 -> +-6 semitones (+-2048)
	}
#else
	fineQ12 = sFine >> 8;                                // 0..4095 = 0..+12 semitones
#endif

	// ---- fundamental pitch (Q12 octaves above C0) & formant (above 5 Hz) --
	const int32_t pF = octIdx * 4096 + fineQ12 + (int32_t)CVIn1() * CV_TO_Q12;

	sForm += ((((int32_t)val[P_FORM]) << 8) - sForm) >> 5;
	const int32_t pM = (int32_t)(((uint32_t)(sForm >> 4) * (uint32_t)PMAX_FORM_Q12) >> 16)
	                 + (int32_t)CVIn2() * CV2_Q12_PER_COUNT;

	const uint32_t incF = Q12ToInc(pF, BASE_INC_C0,  PMAX_FUND_Q12);
	const uint32_t incP = Q12ToInc(pM, BASE_INC_5HZ, PMAX_FORM_Q12);

	// ---- wave position: built-in morph and 64-frame scan -----------------
	{
		int32_t k = (int32_t)val[P_WAVE] + (sOffWave >> 8);   // knob + Audio In 1
		if (k > 4095) k = 4095;

		int32_t m = k * 2 + (k >> 9);                    // reaches 8192 just below max
		if (m > 8192) m = 8192;
		bSeg  = (m >= 4096) ? 1 : 0;                     // 0: sine->tri, 1: tri->saw
		bFrac = m - bSeg * 4096;                         // 0..4096

		const int32_t k63 = k * (WT_FRAMES - 1);
		const int32_t pos = k63 + ((k63 + 2048) >> 12);  // 0 .. 63*4096 exactly
		wFrame0 = (uint32_t)(pos >> 12);                 // 0..63
		wFrame1 = (wFrame0 < WT_FRAMES - 1) ? wFrame0 + 1 : wFrame0;
		wBlend  = pos & 4095;
	}

	// ---- window / mask parameters ----------------------------------------
	const uint32_t win   = (uint32_t)val[P_WIN] >> 10;                       // 0..3
	const uint32_t maskN = ((uint32_t)val[P_RANGE] * 100u) >> 12;            // 0..99
	int32_t maskK = (int32_t)val[P_MASK] + (sOffMask >> 8);                  // knob + Audio In 2
	if (maskK > 4095) maskK = 4095;
	const uint32_t maskM = ((uint32_t)maskK * (maskN + 1u)) >> 12;           // 0..N

	// ---- oscillator ------------------------------------------------------
	const int32_t s  = Render(incF, incP, win, maskN, maskM);
	const int32_t o1 = masked ? 0 : s;
	const int32_t o2 = masked ? s : 0;
	AudioOut1((int16_t)o1);
	AudioOut2((int16_t)o2);

	// ---- LEDs (updated every 16 samples) ---------------------------------
	const int32_t a1 = o1 < 0 ? -o1 : o1;
	const int32_t a2 = o2 < 0 ? -o2 : o2;
	peak[0] = (a1 > peak[0]) ? a1 : peak[0] - ((peak[0] >> 11) + 1);
	peak[1] = (a2 > peak[1]) ? a2 : peak[1] - ((peak[1] >> 11) + 1);
	if (peak[0] < 0) peak[0] = 0;
	if (peak[1] < 0) peak[1] = 0;
	if (trig) flash[masked ? 1 : 0] = 4095;
	for (int i = 0; i < 2; i++) { if (flash[i] > 8) flash[i] -= 8; else flash[i] = 0; }

	if ((ledDiv++ & 15u) == 0)
	{
		LedBrightness(0, (uint16_t)(peak[0] * 2));
		LedBrightness(1, (uint16_t)(peak[1] * 2));
		LedBrightness(2, (uint16_t)flash[0]);
		LedBrightness(3, (uint16_t)flash[1]);
		LedBrightness(4, anyLocked ? 4095 : 0);
		LedBrightness(5, ledPulse > 0 ? 4095 : 0);
	}
}

int main()
{
	static PulsarVCO card;
	card.Run();
	return 0;
}
