package mavicfinder.hackrftx;

import java.util.Random;

/** What the HackRF streams: sample rate, baseband filter, LO offset from the requested frequency, and one period of IQ. */
public class Signal {
    public final String name;
    public final int rate, filterBw, offset;
    public final byte[] iq;  // interleaved int8 I/Q, streamed in a loop

    Signal(String name, int rate, int filterBw, int offset, byte[] iq) {
        this.name = name; this.rate = rate; this.filterBw = filterBw; this.offset = offset; this.iq = iq;
    }

    /**
     * CW, as in hackrf_cw.py: 2 Msps, LO 250 kHz below, complex tone at +250 kHz (amplitude 127), so the tone lands on
     * the requested frequency and the LO leak stays 250 kHz away.
     */
    public static Signal cw() {
        int rate = 2_000_000, offset = 250_000, period = rate / offset;  // 8 samples
        byte[] iq = new byte[2 * period];
        for (int k = 0; k < period; k++) {
            double ph = 2 * Math.PI * k / period;
            iq[2 * k] = (byte) Math.round(127 * Math.cos(ph));
            iq[2 * k + 1] = (byte) Math.round(127 * Math.sin(ph));
        }
        // 1.75 MHz is what libhackrf picks for 2 Msps (0.75 * rate, rounded up to a MAX2837 setting)
        return new Signal("CW", rate, 1_750_000, offset, iq);
    }

    /**
     * Mavic 3 video link look-alike (docs/findings/mavic_link.md): a noise-like block 0.9 * rate wide centred on the
     * requested frequency, sent as 4 bursts of ~1 ms on a 1 ms grid in every 10 ms frame (40% airtime). The bursts
     * are OFDM-like: random QPSK on the subcarriers of a 256-point IFFT within +-0.45 * rate, DC subcarrier empty.
     * The LO sits on the centre, so its leak shows as a narrow spike in the middle of the block. One 10 ms frame is
     * streamed in a loop, 2 bytes per sample over USB.
     *
     * The real link is 18 MHz wide (rate 20 Msps, 40 MB/s), but the Redmi Note 10 Pro tops out at a steady
     * 28.5 MB/s, so the app uses the 10 MHz-mode look-alike: 10 Msps, 9 MHz wide, 20 MB/s.
     *
     * Too weak to see with the current HackRF antenna (2026-10-17, same table as the Pluto): spread over 9 MHz it
     * sits ~14 dB under the noise where the CW tone is 34 dB over it. A matched filter confirmed the bursts and the
     * 10 ms timing on air. Needs a proper 5.8 GHz antenna on the HackRF before use.
     */
    public static Signal mavicBursts(int rate, int filterBw) {
        int n = 256, frame = rate / 100;  // 10 ms
        int symbolsPerBurst = rate / 1000 / n;  // 0.998 ms at 10 or 20 Msps
        int half = (int) (0.45 * n);  // 115 subcarriers each side: +-0.45 * rate
        int[] burstStartsMs = {0, 2, 4, 6};
        double rms = 127 / 4.0;  // OFDM peaks run ~10 dB over RMS; 12 dB headroom, the rare rest is clipped
        double scale = rms / Math.sqrt(4.0 * half);  // unnormalised IFFT: E|x|^2 = sum |X|^2 = 2 subcarriers * 2 per QPSK
        Random rnd = new Random(5819);
        byte[] iq = new byte[2 * frame];  // zeros between bursts
        double[] re = new double[n], im = new double[n];
        for (int ms : burstStartsMs) {
            int pos = ms * (rate / 1000);
            for (int s = 0; s < symbolsPerBurst; s++, pos += n) {
                java.util.Arrays.fill(re, 0);
                java.util.Arrays.fill(im, 0);
                for (int k = 1; k <= half; k++) {
                    re[k] = rnd.nextBoolean() ? 1 : -1;  im[k] = rnd.nextBoolean() ? 1 : -1;
                    re[n - k] = rnd.nextBoolean() ? 1 : -1;  im[n - k] = rnd.nextBoolean() ? 1 : -1;
                }
                ifft(re, im);
                for (int i = 0; i < n; i++) {
                    iq[2 * (pos + i)] = clip(re[i] * scale);
                    iq[2 * (pos + i) + 1] = clip(im[i] * scale);
                }
            }
        }
        return new Signal(String.format("Mavic bursts %.0f MHz", 0.9 * rate / 1e6), rate, filterBw, 0, iq);
    }

    static byte clip(double v) {
        return (byte) Math.max(-127, Math.min(127, Math.round(v)));
    }

    /** In-place radix-2 inverse FFT, unnormalised. */
    static void ifft(double[] re, double[] im) {
        int n = re.length;
        for (int i = 1, j = 0; i < n; i++) {
            int bit = n >> 1;
            for (; (j & bit) != 0; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) {
                double t = re[i]; re[i] = re[j]; re[j] = t;
                t = im[i]; im[i] = im[j]; im[j] = t;
            }
        }
        for (int len = 2; len <= n; len <<= 1) {
            double ang = 2 * Math.PI / len;
            for (int i = 0; i < n; i += len) {
                for (int k = 0; k < len / 2; k++) {
                    double wr = Math.cos(ang * k), wi = Math.sin(ang * k);
                    int a = i + k, b = a + len / 2;
                    double xr = re[b] * wr - im[b] * wi, xi = re[b] * wi + im[b] * wr;
                    re[b] = re[a] - xr; im[b] = im[a] - xi;
                    re[a] += xr; im[a] += xi;
                }
            }
        }
    }
}
