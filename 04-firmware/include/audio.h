// Microphone in, speaker out. 16 kHz, 16 bit, mono.
#pragma once
#include "config.h"
#include <driver/i2s.h>
#include <freertos/stream_buffer.h>
class Audio {
 public:
  volatile int level = 0; volatile bool speaking = false; float volume = 0.6f;
  void begin() {
    i2s_config_t m = {}; m.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM); m.sample_rate = 16000; m.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT; m.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT; m.communication_format = I2S_COMM_FORMAT_STAND_PCM_SHORT; m.dma_buf_count = 6; m.dma_buf_len = 256;
    i2s_driver_install(I2S_NUM_0, &m, 0, nullptr); i2s_pin_config_t mp = {}; mp.mck_io_num = mp.bck_io_num = mp.data_out_num = I2S_PIN_NO_CHANGE; mp.ws_io_num = PIN_MIC_CLK; mp.data_in_num = PIN_MIC_DATA; i2s_set_pin(I2S_NUM_0, &mp);
    i2s_config_t s = {}; s.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX); s.sample_rate = 16000; s.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT; s.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT; s.communication_format = I2S_COMM_FORMAT_STAND_I2S; s.dma_buf_count = 6; s.dma_buf_len = 256; s.tx_desc_auto_clear = true;
    i2s_driver_install(I2S_NUM_1, &s, 0, nullptr); i2s_pin_config_t sp = {}; sp.mck_io_num = sp.data_in_num = I2S_PIN_NO_CHANGE; sp.bck_io_num = PIN_SPK_BCLK; sp.ws_io_num = PIN_SPK_LRC; sp.data_out_num = PIN_SPK_DIN; i2s_set_pin(I2S_NUM_1, &sp);
    uint8_t* mem = (uint8_t*)ps_malloc(BUF + 1); static StaticStreamBuffer_t ctl; out = xStreamBufferCreateStatic(BUF, 1, mem, &ctl);
    xTaskCreatePinnedToCore([](void* a) { ((Audio*)a)->play(); }, "speaker", 4096, this, 5, nullptr, 0);
  }
  // one block of microphone sound, with the steady offset taken out. Returns how many samples.
  int record(int16_t* d, int n) {
    size_t got = 0; i2s_read(I2S_NUM_0, d, n * 2, &got, 100); int k = got / 2; int64_t e = 0;
    for (int i = 0; i < k; i++) { dc += ((int)d[i] * 256 - dc) / 512; int v = (d[i] - dc / 256) * 4; v = constrain(v, -32767, 32767); d[i] = v; e += (int64_t)v * v; }
    level = k ? (int)sqrtf((float)(e / k)) : 0; return k;
  }
  size_t queue(const uint8_t* d, size_t n) { return xStreamBufferSend(out, d, n, pdMS_TO_TICKS(300)); }
  void stop() { xStreamBufferReset(out); }
  void beep(float hz, int ms) { const int n = 16 * ms; int16_t b[160]; for (int i = 0; i < n; i += 160) { for (int k = 0; k < 160; k++) { float env = min(1.0f, min((i + k) / 80.0f, (n - i - k) / 200.0f)); b[k] = 9000 * max(0.0f, env) * sinf(6.2832f * hz * (i + k) / 16000); } xStreamBufferSend(out, b, sizeof b, 50); } }
 private:
  static const size_t BUF = 192 * 1024; StreamBufferHandle_t out; int dc = 0;
  void play() { int16_t b[256], s[512]; for (;;) { size_t n = xStreamBufferReceive(out, b, sizeof b, pdMS_TO_TICKS(60)); speaking = n > 0; if (!n) continue; n /= 2; for (size_t i = 0; i < n; i++) s[2 * i] = s[2 * i + 1] = b[i] * volume; size_t w; i2s_write(I2S_NUM_1, s, n * 4, &w, portMAX_DELAY); } }
};
