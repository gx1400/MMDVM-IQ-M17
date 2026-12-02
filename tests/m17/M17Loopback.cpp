/*
 *   M17 loopback test for MMDVM-IQ.
 *
 *   RX: builds an M17 transmission from the specification (dibit 01 = +3,
 *       00 = +1, 10 = -1, 11 = -3, RRC alpha 0.5, +/-2.4 kHz outer deviation),
 *       FM modulates it at 24 kS/s, then runs it through the same discriminator,
 *       level inversion and RRC matched filter that MMDVM-IQ uses before CM17RX.
 *       It checks that the frames reported to the host match the bits sent.
 *
 *   TX: drives CM17TX with frames, applies the MMDVM-IQ TX scaling and FM
 *       modulator, demodulates with a plain (non-MMDVM) receiver that follows
 *       the specification, and checks the recovered bits and the deviation.
 *
 *   SDR chain: repeats both directions at the SDR sample rate of each SX1255
 *       profile (150 kS/s for the SXceiver, 125 kS/s for the M17 SX1255 HAT)
 *       through CFDUDC, the resampler and IF mixer used by CSDRSoapy, in full
 *       duplex: the spec signal goes in on RX while CM17TX goes out on TX, and
 *       the TX output is received again by a second CFDUDC.
 *
 *   No SDR hardware is involved; this checks the polarity, sync, level and
 *   resampling of the port, not the RF hardware.
 *
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License, or
 *   (at your option) any later version.
 */

#include "Globals.h"
#include "M17Defines.h"
#include "FDUDC.h"

#include <cmath>
#include <complex>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

bool m_duplex = false;
bool m_tx     = false;

CSerialPort serial;
CIO io;
CM17RX m17RX;

void Log(unsigned int level, const char* fmt, ...)
{
  if (level < 2U)
    return;

  va_list ap;
  va_start(ap, fmt);
  ::vfprintf(stdout, fmt, ap);
  va_end(ap);
  ::fputc('\n', stdout);
}

// Values copied from MMDVM-IQ (SDRSoapy.cpp / IO.cpp)
const int32_t FM_DEVIATION        = 550000;
const q15_t   LEVEL_50PC_INVERTED = -128 * 128;
const q15_t   LEVEL_40PC_INVERTED = -102 * 128;
const float   SAMPLE_RATE         = 24000.0F;

// IO.cpp RX matched filter, rcosdesign(0.5, 8, 5, 'sqrt')
static q15_t RRC_0_5_FILTER[] = {-147, -88, 72, 220, 223, 46, -197, -285, -79, 334, 623, 390, -498, -1691, -2363, -1556, 1284, 5872, 11033,
                                 15109, 16656, 15109, 11033, 5872, 1284, -1556, -2363, -1691, -498, 390, 623, 334, -79, -285, -197, 46, 223,
                                 220, 72, -88, -147, 0};

static int failures = 0;

static void check(bool ok, const char* what)
{
  ::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok)
    failures++;
}

// Root raised cosine, alpha 0.5, 8 symbols span, 5 samples/symbol
static std::vector<float> rrc(float alpha, unsigned span, unsigned sps)
{
  std::vector<float> h(span * sps + 1U);
  const int mid = int(h.size() / 2U);
  float sum = 0.0F;
  for (int i = 0; i < int(h.size()); i++) {
    float t = float(i - mid) / float(sps);
    float v;
    if (std::fabs(t) < 1e-6F)
      v = 1.0F - alpha + 4.0F * alpha / float(M_PI);
    else if (std::fabs(std::fabs(4.0F * alpha * t) - 1.0F) < 1e-6F)
      v = alpha / std::sqrt(2.0F) * ((1.0F + 2.0F / float(M_PI)) * std::sin(float(M_PI) / (4.0F * alpha)) +
                                     (1.0F - 2.0F / float(M_PI)) * std::cos(float(M_PI) / (4.0F * alpha)));
    else
      v = (std::sin(float(M_PI) * t * (1.0F - alpha)) + 4.0F * alpha * t * std::cos(float(M_PI) * t * (1.0F + alpha))) /
          (float(M_PI) * t * (1.0F - (4.0F * alpha * t) * (4.0F * alpha * t)));
    h[i] = v;
    sum += v;
  }
  for (auto& v : h)
    v *= float(sps) / sum;     // unity DC gain per polyphase branch
  return h;
}

static std::vector<float> filter(const std::vector<float>& in, const std::vector<float>& h)
{
  std::vector<float> out(in.size(), 0.0F);
  for (size_t n = 0U; n < in.size(); n++) {
    float acc = 0.0F;
    for (size_t k = 0U; k < h.size() && k <= n; k++)
      acc += h[k] * in[n - k];
    out[n] = acc;
  }
  return out;
}

// Specification mapping, MSB first
static int dibitToSymbol(uint8_t d)
{
  switch (d & 0x03U) {
    case 0x01U: return +3;
    case 0x00U: return +1;
    case 0x02U: return -1;
    default:    return -3;
  }
}

static void bytesToSymbols(const uint8_t* data, size_t len, std::vector<int>& syms)
{
  for (size_t i = 0U; i < len; i++)
    for (int s = 6; s >= 0; s -= 2)
      syms.push_back(dibitToSymbol(data[i] >> s));
}

static std::vector<uint8_t> makeFrame(const uint8_t* sync, std::mt19937& rng)
{
  std::vector<uint8_t> f(M17_FRAME_LENGTH_BYTES);
  f[0] = sync[0];
  f[1] = sync[1];
  for (size_t i = 2U; i < f.size(); i++)
    f[i] = uint8_t(rng());
  return f;
}

// FM modulate frequency (Hz) samples into complex baseband, then demodulate
// as SDRSoapy::processIQBlock does (arg of x * conj(x-1), scaled to +/-4096).
static std::vector<q15_t> fmChannel(const std::vector<float>& hz, float noise, std::mt19937& rng)
{
  std::normal_distribution<float> nd(0.0F, noise);
  std::vector<q15_t> out;
  out.reserve(hz.size());
  float phase = 0.0F;
  std::complex<float> prev(1.0F, 0.0F);
  for (float f : hz) {
    phase += 2.0F * float(M_PI) * f / SAMPLE_RATE;
    std::complex<float> x = std::polar(1.0F, phase) + std::complex<float>(nd(rng), nd(rng));
    float d = std::arg(x * std::conj(prev));
    prev = x;
    d *= 4096.0F / float(M_PI);
    out.push_back(q15_t(d + 0.5F));
  }
  return out;
}

// A spec M17 transmission: preamble, LSF, 10 stream frames, EOT, as
// frequency in Hz at 24 kS/s. The frames sent are returned in "sent".
static std::vector<float> specTransmission(std::mt19937& rng, std::vector<std::vector<uint8_t>>& sent, bool invert)
{
  std::vector<int> syms;

  // Preamble: 40 ms of +3/-3
  for (unsigned i = 0U; i < M17_FRAME_LENGTH_SYMBOLS; i++)
    syms.push_back((i & 1U) ? -3 : +3);

  sent.clear();
  sent.push_back(makeFrame(M17_LINK_SETUP_SYNC_BYTES, rng));
  for (int i = 0; i < 10; i++)
    sent.push_back(makeFrame(M17_STREAM_SYNC_BYTES, rng));
  for (auto& f : sent)
    bytesToSymbols(f.data(), f.size(), syms);

  // EOT: EOT sync repeated for a frame
  for (unsigned i = 0U; i < M17_FRAME_LENGTH_BYTES / 2U; i++)
    bytesToSymbols(M17_EOF_SYNC_BYTES, 2U, syms);
  // Trailing carrier
  for (unsigned i = 0U; i < 200U; i++)
    syms.push_back(0);

  // Upsample, shape, map to deviation (800 Hz per symbol unit)
  std::vector<float> up(syms.size() * M17_RADIO_SYMBOL_LENGTH, 0.0F);
  for (size_t i = 0U; i < syms.size(); i++)
    up[i * M17_RADIO_SYMBOL_LENGTH] = float(syms[i]) * 800.0F * (invert ? -1.0F : 1.0F);
  return filter(up, rrc(0.5F, 8U, M17_RADIO_SYMBOL_LENGTH));
}

// Discriminator output (as produced by CSDRSoapy) -> IO.cpp level inversion and
// RRC 0.5 matched filter -> CM17RX, then compare what reaches the host.
static void rxChain(const std::vector<q15_t>& disc, const std::vector<std::vector<uint8_t>>& sent, bool expectValid)
{
  serial.m_frames.clear();

  // IO.cpp: x LEVEL_50PC_INVERTED, RRC 0.5 matched filter, 2 sample blocks
  m17RX.reset();
  arm_fir_instance_q15 fir;
  q15_t state[70U] = {0};
  fir.numTaps = 42U;
  fir.pState  = state;
  fir.pCoeffs = RRC_0_5_FILTER;

  for (size_t i = 0U; i + 2U <= disc.size(); i += 2U) {
    q15_t s[2U];
    uint16_t rssi[2U] = {1000U, 1000U};
    for (int j = 0; j < 2; j++) {
      q31_t r = disc[i + j] * LEVEL_50PC_INVERTED;
      s[j] = q15_t(__SSAT((r >> 15), 16));
    }
    q15_t vals[2U];
    ::arm_fir_fast_q15(&fir, s, vals, 2U);
    m17RX.samples(vals, rssi, 2U);
  }

  int lsf = 0, stream = 0, eot = 0, lost = 0, match = 0, idx = 0;
  for (auto& f : serial.m_frames) {
    if (f.type == 0x45U) lsf++;
    if (f.type == 0x46U) stream++;
    if (f.type == 0x48U) lost++;
    if (f.type == 0x49U) eot++;
    if ((f.type == 0x45U || f.type == 0x46U) && idx < int(sent.size())) {
      // data[0] is the flag byte, then 48 frame bytes, then 2 RSSI bytes
      int errs = 0;
      for (size_t b = 0U; b < M17_FRAME_LENGTH_BYTES && b + 1U < f.data.size(); b++)
        errs += __builtin_popcount(sent[idx][b] ^ f.data[b + 1U]);
      if (getenv("M17_DEBUG"))
        ::printf("    frame %d type %02X len %zu bit errors %d\n", idx, f.type, f.data.size(), errs);
      if (f.data.size() >= M17_FRAME_LENGTH_BYTES + 1U &&
          std::equal(sent[idx].begin(), sent[idx].end(), f.data.begin() + 1))
        match++;
      idx++;
    }
  }

  ::printf("  frames to host: LSF=%d stream=%d EOT=%d lost=%d, bit-exact=%d/%zu\n", lsf, stream, eot, lost, match, sent.size());

  if (!expectValid) {
    // The LSF and stream syncs are bit inverses of each other, so an inverted
    // signal still locks, but every frame is wrong (the host's CRC rejects it).
    check(match == 0, "inverted signal yields no valid frames (polarity is significant)");
    return;
  }

  check(lsf == 1, "one link setup frame");
  check(stream == 10, "ten stream frames");
  check(match == int(sent.size()), "every frame bit-exact");
  check(eot == 1 && lost == 0, "EOT seen, no lost-lock");
}

static void testRX(float noise, bool invert)
{
  ::printf("RX test: spec M17 -> MMDVM-IQ demod -> CM17RX (noise %.2f%s)\n", noise, invert ? ", inverted deviation" : "");

  std::mt19937 rng(17);
  std::vector<std::vector<uint8_t>> sent;
  std::vector<float> hz = specTransmission(rng, sent, invert);
  rxChain(fmChannel(hz, noise, rng), sent, !invert);
}

// Queue an LSF, 6 stream frames and an EOT into a fresh CM17TX and run it
// until it has emitted everything; returns the 24 kS/s q15 output (before the
// SDR scaling) and the data frames in "sent".
static std::vector<q15_t> runM17TX(std::mt19937& rng, std::vector<std::vector<uint8_t>>& sent)
{
  io.m_txSamples.clear();
  m_tx = false;

  CM17TX tx;
  tx.setTXDelay(0U);

  sent.clear();
  sent.push_back(makeFrame(M17_LINK_SETUP_SYNC_BYTES, rng));
  for (int i = 0; i < 6; i++)
    sent.push_back(makeFrame(M17_STREAM_SYNC_BYTES, rng));

  // MMDVMHost ends a transmission with an EOT frame; it also flushes the
  // modulation filter so the final data frame goes out in full.
  std::vector<uint8_t> eotFrame;
  for (unsigned i = 0U; i < M17_FRAME_LENGTH_BYTES / 2U; i++) {
    eotFrame.push_back(M17_EOF_SYNC_BYTES[0]);
    eotFrame.push_back(M17_EOF_SYNC_BYTES[1]);
  }
  std::vector<std::vector<uint8_t>> queued = sent;
  queued.push_back(eotFrame);

  for (auto& f : queued) {
    uint8_t buf[M17_FRAME_LENGTH_BYTES + 1U];
    buf[0] = 0x00U;
    std::copy(f.begin(), f.end(), buf + 1);
    if (tx.writeData(buf, sizeof(buf)) != 0U)
      check(false, "writeData accepted frame");
  }
  for (int i = 0; i < 20000; i++)
    tx.process();

  return io.m_txSamples;
}

// CSDRSoapy::write scaling plus the processIQBlock phase accumulator
struct Modulator {
  uint32_t m_phase = 0U;

  std::complex<float> next(q15_t s)
  {
    q31_t r = s * LEVEL_40PC_INVERTED;
    q15_t v = q15_t(__SSAT((r >> 15), 16));
    m_phase += uint32_t(int32_t(v) * FM_DEVIATION);
    return std::polar(1.0F, float(m_phase) * float(M_PI / 0x80000000UL));
  }
};

// Spec receiver on instantaneous frequency (Hz, 24 kS/s): RRC matched filter,
// LSF sync search, 4 level slicer. Checks polarity, bits and deviation.
static void specReceiver(const std::vector<float>& hz, const std::vector<std::vector<uint8_t>>& sent)
{
  std::vector<float> mf = filter(hz, rrc(0.5F, 8U, M17_RADIO_SYMBOL_LENGTH));
  for (auto& v : mf)
    v /= float(M17_RADIO_SYMBOL_LENGTH);

  std::vector<int> lsfSync;
  bytesToSymbols(M17_LINK_SETUP_SYNC_BYTES, 2U, lsfSync);

  auto corrAt = [&](size_t p) {
    float c = 0.0F;
    for (size_t k = 0U; k < 8U; k++)
      c += mf[p + k * M17_RADIO_SYMBOL_LENGTH] * float(lsfSync[k]);
    return c;
  };

  float best = 0.0F; size_t bestPos = 0U;
  for (size_t p = 0U; p + 8U * M17_RADIO_SYMBOL_LENGTH < mf.size(); p++) {
    float c = corrAt(p);
    if (c > best) { best = c; bestPos = p; }
  }
  if (getenv("M17_DEBUG"))
    ::printf("    best corr %.0f at %zu of %zu\n", best, bestPos, mf.size());

  // The stream sync is the exact inverse of the LSF sync, so a polarity error
  // would make the strongest LSF match land on a stream frame instead.
  // Skip the first 25 ms: the start-up transient of the filters (and the
  // phase of a near-zero carrier) is not signal.
  float neg = 0.0F; size_t negPos = 0U;
  for (size_t p = 600U; p < bestPos; p++) {
    float c = corrAt(p);
    if (c < neg) { neg = c; negPos = p; }
  }
  if (getenv("M17_DEBUG"))
    ::printf("    most negative before LSF: %.0f at %zu (LSF %.0f at %zu)\n", neg, negPos, best, bestPos);
  check(best > 0.0F && -neg < best * 0.9F, "LSF precedes stream frames with spec polarity (dibit 01 = +deviation)");

  // Measure outer deviation and slice
  std::vector<float> symVals;
  size_t nSyms = sent.size() * M17_FRAME_LENGTH_SYMBOLS;
  for (size_t k = 0U; k < nSyms; k++) {
    size_t p = bestPos + k * M17_RADIO_SYMBOL_LENGTH;
    if (p >= mf.size()) break;
    symVals.push_back(mf[p]);
  }
  float maxAbs = 0.0F;
  for (float v : symVals) maxAbs = std::max(maxAbs, std::fabs(v));
  float outer = 0.0F; int nOuter = 0;
  for (float v : symVals) if (std::fabs(v) > maxAbs * 0.66F) { outer += std::fabs(v); nOuter++; }
  outer /= float(nOuter ? nOuter : 1);
  float thresh = outer * 2.0F / 3.0F;

  std::vector<uint8_t> bits;
  for (float v : symVals) {
    uint8_t d;
    if (v > thresh)       d = 0x01U;
    else if (v > 0.0F)    d = 0x00U;
    else if (v > -thresh) d = 0x02U;
    else                  d = 0x03U;
    bits.push_back(d);
  }

  int match = 0;
  for (size_t f = 0U; f < sent.size(); f++) {
    bool ok = true;
    for (size_t b = 0U; b < M17_FRAME_LENGTH_BYTES && ok; b++) {
      uint8_t v = 0U;
      for (int s = 0; s < 4; s++) {
        size_t i = f * M17_FRAME_LENGTH_SYMBOLS + b * 4U + s;
        if (i >= bits.size()) { ok = false; break; }
        v = uint8_t((v << 2) | bits[i]);
      }
      if (v != sent[f][b]) ok = false;
    }
    if (ok) match++;
  }

  ::printf("  outer (+/-3) deviation %.0f Hz (spec 2400 Hz), bit-exact frames %d/%zu\n", outer, match, sent.size());
  check(match == int(sent.size()), "every transmitted frame decodes bit-exact");
  check(outer > 1500.0F && outer < 2700.0F, "outer deviation in a sane range");
}

static void testTX()
{
  ::printf("TX test: CM17TX -> MMDVM-IQ FM modulator -> spec demodulator\n");

  std::mt19937 rng(42);
  std::vector<std::vector<uint8_t>> sent;
  std::vector<q15_t> txSamples = runM17TX(rng, sent);

  Modulator mod;
  std::vector<std::complex<float>> iq;
  for (q15_t s : txSamples)
    iq.push_back(mod.next(s));

  std::vector<float> hz;
  for (size_t i = 1U; i < iq.size(); i++)
    hz.push_back(std::arg(iq[i] * std::conj(iq[i - 1U])) * SAMPLE_RATE / (2.0F * float(M_PI)));

  specReceiver(hz, sent);
}

// Full duplex through CFDUDC at the SDR rate, with the FDUDC parameters from
// CSDRSoapy::setParameters for the given profile.
static void testSDRChain(const char* name, unsigned resampNum, unsigned resampDen, size_t blockSize, float cutoff)
{
  const double fs = 24000.0 * double(resampDen) / double(resampNum);
  ::printf("SDR chain test: %s, %.0f S/s, FDUDC %u/%u, block %zu\n", name, fs, resampNum, resampDen, blockSize);

  const unsigned resampLen = 11U;
  const unsigned ifNum = 1U, ifDen = 12U;

  // RX input: spec M17, FM modulated at the SDR rate, sitting at +fs/12 as it
  // does when CSDRSoapy tunes the SX1255 fs/12 below the channel.
  std::mt19937 rng(17);
  std::vector<std::vector<uint8_t>> rxSent;
  std::vector<float> hz24 = specTransmission(rng, rxSent, false);

  // TX: CM17TX output queued for the callback
  std::mt19937 rngTx(42);
  std::vector<std::vector<uint8_t>> txSent;
  std::vector<q15_t> txSamples = runM17TX(rngTx, txSent);

  // Keep the RX input running (unmodulated carrier) until the TX burst plus
  // the filter delays has gone out, as a real SDR keeps streaming.
  if (hz24.size() < txSamples.size() + 2400U)
    hz24.resize(txSamples.size() + 2400U, 0.0F);

  const size_t nIn = size_t(double(hz24.size()) * fs / 24000.0);
  std::vector<std::complex<float>> rfIn(nIn);
  std::normal_distribution<float> nd(0.0F, 0.02F);
  double phase = 0.0;
  for (size_t n = 0U; n < nIn; n++) {
    double t = double(n) * 24000.0 / fs;                // index into hz24
    size_t i = size_t(t);
    double frac = t - double(i);
    double f = (i + 1U < hz24.size()) ? hz24[i] * (1.0 - frac) + hz24[i + 1U] * frac : 0.0;
    phase += 2.0 * M_PI * (f + fs * ifNum / ifDen) / fs;
    rfIn[n] = std::polar(1.0F, float(std::fmod(phase, 2.0 * M_PI))) + std::complex<float>(nd(rng), nd(rng));
  }

  // Radio A: the MMDVM-IQ end. Same callback structure as processIQBlock.
  CFDUDC a(resampNum, resampDen, ifNum, ifDen, ifNum, ifDen, resampLen, cutoff);
  Modulator mod;
  std::complex<float> prevRx(0.0F, 0.0F);
  std::vector<q15_t> disc;
  size_t txPtr = 0U;
  std::vector<std::complex<float>> rfOut;

  for (size_t n = 0U; n + blockSize <= rfIn.size(); n += blockSize) {
    std::vector<std::complex<float>> buffer(rfIn.begin() + n, rfIn.begin() + n + blockSize);
    a.process(buffer, [&](std::complex<float> rxIQ) {
      std::complex<float> txIQ = {0.0F, 0.0F};
      if (txPtr < txSamples.size())
        txIQ = mod.next(txSamples[txPtr++]);

      float d = std::arg(rxIQ * std::conj(prevRx));
      prevRx = rxIQ;
      d *= 4096.0F / float(M_PI);
      disc.push_back(q15_t(d + 0.5F));
      return txIQ;
    });
    rfOut.insert(rfOut.end(), buffer.begin(), buffer.end());
  }

  ::printf("  RX through CFDUDC:\n");
  rxChain(disc, rxSent, true);

  // Radio B: receive radio A's TX output with a second CFDUDC
  CFDUDC b(resampNum, resampDen, ifNum, ifDen, ifNum, ifDen, resampLen, cutoff);
  std::complex<float> prevB(0.0F, 0.0F);
  std::vector<float> hzTx;
  for (size_t n = 0U; n + blockSize <= rfOut.size(); n += blockSize) {
    std::vector<std::complex<float>> buffer(rfOut.begin() + n, rfOut.begin() + n + blockSize);
    b.process(buffer, [&](std::complex<float> rxIQ) {
      hzTx.push_back(std::arg(rxIQ * std::conj(prevB)) * SAMPLE_RATE / (2.0F * float(M_PI)));
      prevB = rxIQ;
      return std::complex<float>(0.0F, 0.0F);
    });
  }

  ::printf("  TX through CFDUDC (DUC -> DDC):\n");
  specReceiver(hzTx, txSent);
}

int main()
{
  testRX(0.0F, false);
  testRX(0.15F, false);
  testRX(0.0F, true);
  testTX();

  // Parameters from CSDRSoapy::setParameters
  testSDRChain("SXceiver (Type=sx), 38.4 MHz", 4U, 25U, 512U, 0.5F);
  testSDRChain("M17 SX1255 HAT (Type=m17hat), 32 MHz", 24U, 125U, 512U, 0.5F);

  ::printf("%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
