// Clock characterization only: Sony main + stock extension board, SDK 3.4.7.
// Do not use on the custom carrier: its power/isolation sequence is absent.
#include <Audio.h>

static AudioClass *audio;
static char samples[16384] __attribute__((aligned(4)));
static volatile uint8_t attention_code;
static bool running;
static bool used;
static uint32_t last_report;
static uint32_t byte_count;

static void attention(const ErrorAttentionParam *event)
{
  if (event->error_code > attention_code) attention_code = event->error_code;
}

static void require_ok(const char *operation, err_t result)
{
  if (result == AUDIOLIB_ECODE_OK) return;
  printf("FAIL %s: %d. Clock state unknown; reset the stock board.\n",
         operation, static_cast<int>(result));
  while (true) delay(100);
}

void setup()
{
  Serial.begin(115200);
  audio = AudioClass::getInstance();
}

void loop()
{
  const int command = Serial.available() ? Serial.read() : -1;
  if (command == 'g' && !used) {
    used = true;
    require_ok("begin", audio->begin(attention));
    require_ok("digital mode", audio->setRecorderMode(
        AS_SETRECDR_STS_INPUTDEVICE_MIC, 0, 163840, true));
    // 48 kHz PCM uses no encoder/SRC file in this SDK. No SD is required.
    require_ok("initRecorder", audio->initRecorder(
        AS_CODECTYPE_PCM, "/mnt/sd0/BIN", AS_SAMPLINGRATE_48000,
        AS_BITLENGTH_16, 8));
    require_ok("startRecorder", audio->startRecorder());
    running = true;
    last_report = millis();
    puts("RUN 8ch / 48000 Hz / 16 bit. Send s to stop; reset to repeat.");
  }
  if (!running) {
    delay(1);
    return;
  }
  if (command == 's' || attention_code >= AS_ATTENTION_CODE_WARNING) {
    printf("STOP attention=%u\n", attention_code);
    require_ok("stopRecorder", audio->stopRecorder());
    // Discard remaining samples: this sketch never saves audio.
    require_ok("setReadyMode", audio->setReadyMode());
    require_ok("end", audio->end());
    running = false;
    return;
  }
  uint32_t count = 0;
  const err_t result = audio->readFrames(samples, sizeof(samples), &count);
  // A short destination buffer is valid here; the remainder stays in FIFO.
  if (result != AUDIOLIB_ECODE_INSUFFICIENT_BUFFER_AREA)
    require_ok("readFrames", result);
  byte_count += count;
  const uint32_t now = millis();
  if (now - last_report >= 1000) {
    printf("elapsed_ms=%lu bytes=%lu attention=%u\n",
           static_cast<unsigned long>(now - last_report),
           static_cast<unsigned long>(byte_count), attention_code);
    byte_count = 0;
    last_report = now;
  }
  if (!count) delay(1);
}
