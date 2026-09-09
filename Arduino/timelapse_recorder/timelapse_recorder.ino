/*
---------------------
Name: timelapse_recorder.ino
Author: Ryotaro Okamoto
Started: 2023/1/30
Last Modified: 2026/09/09
Purpose: To perform time-lapse audio recordings using Sony Spresense
Reference: https://doi.org/10.1111/2041-210X.14474
---------------------
Description:
This script is for making time-lapse audio recoder with Sony Spresense.
You can record a given length of audio and write it to .wav or .mp3 file.
This script performs an interval recording with a given schedule (the starting time, ending time, and interval).

The overview of the recording process is:
1. Receive GNSS signals and set RTC time at power-on.
2. Recording and saving an audio.
3. Calculate the next booting time and attempt daily GNSS correction between recordings.
4. Going to deep sleep.

You must install DSP files in your SD card before starting. Follow the instruction below.
https://developer.sony.com/spresense/development-guides/arduino_tutorials_en.html#_install_dsp_files

Also you can learn how to attach a microphone to your Spresense with the document below.
https://developer.sony.com/spresense/development-guides/hw_docs_en.html#_how_to_use_microphones

Please make sure that the memory size is set to be 1024 kb (Tools -> Memory in ArduinoIDE, especially in HiRes recording)

Sometime the recording preocess fails for some reason (e.g., audio library error, file writing wrror).
This script utilizes the Watchdog function of Spresense to avoid the whole process freezing after such errors.
The Watchdog monitors the recording loop and if something wrong happened (e.g., file writing error), it will kill the process and reset the hardware.
*/

// Loading libraries
#include <GNSS.h>
#include <LowPower.h>
#include <RTC.h>

// Defining the schedule structure
typedef struct { 
 int start_h;
 int end_h;
 int m[100];
} schedule;

#include <SDHCI.h>
#include <Audio.h>
#include <Watchdog.h>
#define BAUDRATE 115200
#define MY_TIMEZONE_IN_SECONDS (9 * 60 * 60) // 9 * 60 * 60 means JST. Modify if required since the GNSS time is UTC.

enum operation_mode_t {
  MODE_TIMELAPSE,
  MODE_CONTINUOUS
};

/* Operation mode
-----------------------------------------------------------------------------------------------*/
static const operation_mode_t operation_mode = MODE_TIMELAPSE;
static const int continuous_start_index = 1;
/*---------------------------------------------------------------------------------------------*/

/* Time-lapse Parameters
-----------------------------------------------------------------------------------------------*/
schedule s = {17,7, {0,10, 20, 30, 40, 50}}; // {start time (O'clock), end time (O'clock), {start time in every hour}}
// Above schedule means that the recording starts at 0min, 5min, 10min, 15min in every hour from 1:00 to 24:00.
//If you specify s = {17,7,{0,20,40}}, The recording will be start at 17:00 and stop at 7:00 (7:20 and 7:40 will not be created).
/*---------------------------------------------------------------------------------------------*/

/* Audio Parameters
-----------------------------------------------------------------------------------------------*/
/* The audio codec. AS_CODECTYPE_MP3 or AS_CODECTYPE_WAV */
static const int32_t codec =  AS_CODECTYPE_WAV;

/*---------- 
The recording time in sec. 
Note that finishing recording requires about 10 seconds.
Long recording time (10 min >) may cause file writing error.
If you want to record a long audio, you should divide it into several short recordings.

Example: Recording 20 min audio in every O'clock
schedule s = {1, 24, {0, 5, 10, 15}}; // Start recording at 0min, 5min, 10min, 15min in every hour
static const int32_t recording_time = 290; // 290 sec = 4min 50sec (10 sec for finishing recording)
*/
static const int32_t recording_time = 300;

/*----------
The gain of the microphone.
The range is 0 to 21 [dB] for analog microphones and -78.5 to 0 [dB] for digital microphones.
For an analog microphone, specify an integer value multiplied by 10 for input_gain, for example, 100 when setting 10 [dB].
For a digital microphone, specify an integer value multiplied by 100 for input_gain, for example -5 when setting -0.05 [dB].
*/
static const int32_t gain = 100; // Max gain is 210, that means 21dB

/* ----------
Using digital mic? 
ChirpArray uses analog microphone, so set false.
*/
static const bool is_digital = false;

/*----------
Mono or Stereo? 
AS_CHANNEL_STEREO, AS_CHANNEL_STEREO, or AS_CHANNEL_4CH 
*/
static const int32_t channel = AS_CHANNEL_4CH;

/*---------- 
The sumpling rate. MP3 supports 48kHz ( AS_SAMPLINGRATE_48000 ) 
WAV supports 16000, 48000, 192000.
Note that 192 kHz recording is not available in 4CH recording due to the writing speed to the SD card.
*/
static const int32_t sr = AS_SAMPLINGRATE_16000;

/* ----------
The output directory to save audio files */
String out_dir = "AUDIO";

/*---------------------------------------------------------------------------------------------*/
/* Parameters for WAV recording
-----------------------------------------------------------------------------------------------*/
static const uint8_t  recoding_bit_length = 16; // Bitrate of wav recording. 16 or 24
/*---------------------------------------------------------------------------------------------*/


/* For timelapse operation
-----------------------------------------------------------------------------------------------*/
// Define when to start recording
static const int recording_start_second = 0; // start recording at 0 sec of each minutes
// Wating time between boot and recording
static const int boot_to_record_delay = 15; // boot 15 sec earlier than the recording time
// Daily correction needs this entire window before the next scheduled wakeup.
static const uint32_t daily_sync_timeout_ms = 180000;
static const int sync_cleanup_seconds = 5;
static const char *sync_day_file = "RTC_SYNC.DAT"; // last attempt (local date), retained across deep sleep

const char* boot_cause_strings[] = {
  "Power On Reset with Power Supplied",
  "System WDT expired or Self Reboot",
  "Chip WDT expired",
  "WKUPL signal detected in deep sleep",
  "WKUPS signal detected in deep sleep",
  "RTC Alarm expired in deep sleep",
  "USB Connected in deep sleep",
  "Others in deep sleep",
  "SCU Interrupt detected in cold sleep",
  "RTC Alarm0 expired in cold sleep",
  "RTC Alarm1 expired in cold sleep",
  "RTC Alarm2 expired in cold sleep",
  "RTC Alarm Error occurred in cold sleep",
  "Unknown(13)",
  "Unknown(14)",
  "Unknown(15)",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "GPIO detected in cold sleep",
  "SEN_INT signal detected in cold sleep",
  "PMIC signal detected in cold sleep",
  "USB Disconnected in cold sleep",
  "USB Connected in cold sleep",
  "Power On Reset",
};

void printBootCause(bootcause_e bc)
{
  Serial.println("--------------------------------------------------");
  Serial.print("Boot Cause: ");
  Serial.print(boot_cause_strings[bc]);
  if ((COLD_GPIO_IRQ36 <= bc) && (bc <= COLD_GPIO_IRQ47)) {
    // Wakeup by GPIO
    int pin = LowPower.getWakeupPin(bc);
    Serial.print(" <- pin ");
    Serial.print(pin);
  }
  Serial.println();
  Serial.println("--------------------------------------------------");
}

SpGnss Gnss;
int continuous_index = continuous_start_index;

String printClock(RtcTime &rtc)
{
  char buf [14];
  sprintf(buf,
          "%04d%02d%02d_%02d%02d",
          rtc.year(), rtc.month(), rtc.day(),
          rtc.hour(), rtc.minute()
        );
  String str = String(buf);
  return str;
}

String printSequenceNumber(int index)
{
  char buf[13];
  sprintf(buf, "%06d", index);
  return String(buf);
}

// timeout_ms == 0 is reserved for initial acquisition before recording starts.
// Daily updates must stay between the completed recording and the next wakeup.
bool setRTC(uint32_t timeout_ms, uint32_t earliest_time, uint32_t latest_time)
{
  uint32_t started = millis();
  if (Gnss.begin() != 0)
  {
    Serial.println("GNSS begin failed; RTC unchanged.");
    return false;
  }
  Gnss.select(GPS);
  Gnss.select(QZ_L1CA);
  Gnss.select(QZ_L1S);
  if (Gnss.start() != 0)
  {
    Serial.println("GNSS start failed; RTC unchanged.");
    Gnss.end();
    return false;
  }

  bool synced = false;
  ledOn(LED0);
  while (timeout_ms == 0 || (uint32_t)(millis() - started) < timeout_ms)
  {
    if (timeout_ms != 0)
    {
      Watchdog.kick();
      if (RTC.getTime().unixtime() >= latest_time) break;
    }
    if (Gnss.isUpdate()) // Non-blocking: no indefinite wait at the recording deadline.
    {
      SpNavData nav = {};
      Gnss.getNavData(&nav);
      SpGnssTime *time = &nav.time;
      // Reject the receiver's estimated/previous time before a fresh GNSS fix.
      if (nav.type == 1 && nav.posDataExist &&
          (nav.posFixMode == 2 || nav.posFixMode == 3) &&
          time->year > 2000 && time->year < 2100 &&
          time->month >= 1 && time->month <= 12 &&
          time->day >= 1 && time->day <= 31 &&
          time->hour < 24 && time->minute < 60 && time->sec < 60 &&
          time->usec < 1000000)
      {
        RtcTime utc(time->year, time->month, time->day,
                    time->hour, time->minute, time->sec, time->usec * 1000);
        // RtcTime::operator+= drops subseconds; preserve them explicitly.
        RtcTime gps(utc.unixtime() + MY_TIMEZONE_IN_SECONDS, utc.nsec());
        if (timeout_ms != 0 &&
            ((uint32_t)(millis() - started) >= timeout_ms ||
             RTC.getTime().unixtime() >= latest_time ||
             gps.unixtime() <= earliest_time || gps.unixtime() >= latest_time))
        {
          Serial.println("GNSS correction would cross recording window; RTC unchanged.");
          break;
        }
        RTC.setTime(gps); // Correct fractional-second drift as well.
        synced = true;
        Serial.println("RTC synchronized with GNSS.");
        break;
      }
    }
    delay(10);
  }
  if (Gnss.stop() != 0) Serial.println("GNSS stop error.");
  if (Gnss.end() != 0) Serial.println("GNSS end error.");
  ledOff(LED0);
  if (!synced) Serial.println("GNSS sync failed or timed out; keeping RTC and recording schedule.");
  return synced;
}

void setLowPower()
{
  bootcause_e bc = LowPower.bootCause();
  if ((bc == POR_SUPPLY) || (bc == POR_NORMAL)) {
    Serial.println("ChirpArray starting!");
  } else {
    Serial.println("wakeup from deep sleep");
  }
  // Print the boot cause
  printBootCause(bc);
}

void findMinute(schedule s, int *next_minute, int *next_hour, int *next_date, RtcTime &rtc)
{
  bool find_m = false;
  int i;
  int m_len = sizeof(s.m) / sizeof(int);
  
  // Find a minute later than current time
  for (i = 0; i < m_len; i++)
  {
    if (s.m[i] > rtc.minute()){
      *next_minute = s.m[i];
      *next_hour = rtc.hour();
      *next_date = rtc.day();  // No date change since it's within the same hour
      find_m = true;
      break;
    }
  }
  
  // If no minute found later than current time, use the first minute of next hour
  if (!find_m)
  {
    *next_minute = s.m[0];
    *next_hour = rtc.hour() + 1;
    *next_date = rtc.day();
    
    // Handle case when hour exceeds 24
    if (*next_hour >= 24)
    {
      *next_hour = 0;
      *next_date = rtc.day() + 1;
    }
  }
}

int getNextAlarm(schedule s, RtcTime &rtc)
{
  int next_hour;
  int next_minute = s.m[0];
  int next_date = rtc.day();
  
  if (s.start_h > s.end_h)  // Date-crossing schedule (e.g., 17:00~5:00)
  {
    if (rtc.hour() < s.start_h)  // Current time is before start time
    {
      if (rtc.hour() < s.end_h)  // Current time is before end time (within recording period)
      {
        findMinute(s, &next_minute, &next_hour, &next_date, rtc);
      }
      else  // Current time is outside recording period (e.g., between 5:00~17:00)
      {
        next_hour = s.start_h;
        next_minute = s.m[0];
        next_date = rtc.day();  // Start time of today
      }      
    }
    else  // Current time is after start time (within recording period)
    {
      findMinute(s, &next_minute, &next_hour, &next_date, rtc);
      
      // Important: Handle case when next recording time exceeds end time
      if (next_hour >= 24)  // When it goes to next day
      {
        if ((next_hour % 24) >= s.end_h)  // When it exceeds end time of next day
        {
          next_hour = s.start_h;
          next_minute = s.m[0];
          next_date = rtc.day() + 1;  // Start time of next day
        }
      }
    }
  }
  else  // Normal schedule (no date crossing)
  {
    if ((rtc.hour() >= s.start_h) & (rtc.hour() <= s.end_h))
    {
      findMinute(s, &next_minute, &next_hour, &next_date, rtc);
    } else if (rtc.hour() < s.start_h) 
    {
      next_hour = s.start_h;
      next_minute = s.m[0];
      next_date = rtc.day();
    }
    else
    {
      next_hour = s.start_h;
      next_minute = s.m[0];
      next_date = rtc.day() + 1;
    }
  }
  
  // Specify recording start time down to seconds
  RtcTime rtc_record_start = RtcTime(rtc.year(), rtc.month(), next_date, 
                                     next_hour, next_minute, recording_start_second);
  
  // Boot time is boot_to_record_delay seconds before recording start time
  RtcTime rtc_to_alarm = rtc_record_start - boot_to_record_delay;
  
  String str_record = printClock(rtc_record_start); 
  String str_boot = printClock(rtc_to_alarm);
  Serial.println("Next recording time: " + str_record);
  Serial.println("Next boot time: " + str_boot);
  
  int sleep_sec = rtc_to_alarm.unixtime() - rtc.unixtime();
  if (sleep_sec < 0)
  {
    sleep_sec = 0;
  }
  return sleep_sec;
}

/*---------------------------------------------------------------------------------------------*/


/* For audio recording
-----------------------------------------------------------------------------------------------*/
int32_t recoding_size;
int buff_size;
String ext;
const int wd_time = 20000; // Watchdog time in ms. if the main loop took more than wd_time, the watchdog will reset the process.

SDClass theSD;
AudioClass *theAudio;

File myFile;

bool ErrEnd = false;

uint32_t localDate(RtcTime rtc)
{
  return rtc.year() * 10000UL + rtc.month() * 100UL + rtc.day();
}

bool rememberSyncDay(uint32_t day)
{
  File state = theSD.open(sync_day_file, FILE_WRITE);
  if (!state) return false;
  bool saved = state.seek(0) &&
               state.write((const uint8_t *)&day, sizeof(day)) == sizeof(day);
  state.flush();
  state.close();
  return saved;
}

void syncRTCOncePerDay(uint32_t recording_started, uint32_t next_wakeup)
{
  RtcTime now = RTC.getTime();
  uint32_t day = localDate(now);
  uint32_t last_day = 0;
  if (theSD.exists(sync_day_file))
  {
    File state = theSD.open(sync_day_file, FILE_READ);
    bool valid = state && state.read(&last_day, sizeof(last_day)) == sizeof(last_day);
    state.close();
    if (!valid || last_day < 20010101 || last_day > 20991231)
    {
      Serial.println("Cannot read RTC_SYNC.DAT; skipping daily GNSS sync.");
      return;
    }
  }
  if (last_day >= day) return;
  // Defer to a later gap without using today's attempt if the full window won't fit.
  if ((int64_t)next_wakeup - now.unixtime() <
      daily_sync_timeout_ms / 1000 + sync_cleanup_seconds) return;
  // Record attempts, including timeouts, so poor reception cannot trigger repeated waits.
  if (!rememberSyncDay(day))
  {
    Serial.println("Cannot save RTC_SYNC.DAT; skipping daily GNSS sync.");
    return;
  }
  Watchdog.kick();
  uint32_t deadline = next_wakeup - sync_cleanup_seconds;
  now = RTC.getTime();
  if (now.unixtime() >= deadline) return;
  uint32_t budget_ms = (deadline - now.unixtime()) * 1000UL;
  if (budget_ms > daily_sync_timeout_ms) budget_ms = daily_sync_timeout_ms;
  Serial.println("Attempting daily GNSS sync between recordings.");
  if (setRTC(budget_ms, recording_started, deadline))
  {
    uint32_t corrected_day = localDate(RTC.getTime());
    if (corrected_day > day && !rememberSyncDay(corrected_day))
      Serial.println("Could not save corrected sync date.");
  }
}

String getContinuousFileName()
{
  String file_name;
  do
  {
    String str_index = printSequenceNumber(continuous_index);
    file_name = out_dir + String("/") + str_index + ext;
    continuous_index++;
  } while (theSD.exists(file_name));

  return file_name;
}

/**
 * @brief Audio attention callback
 *
 * When audio internal error occurc, this function will be called back.
 */

static void audio_attention_cb(const ErrorAttentionParam *atprm)
{
  puts("Attention!");
  
  if (atprm->error_code >= AS_ATTENTION_CODE_WARNING)
    {
      ErrEnd = true;
   }
}

/* To initialize the audio device
---------------------------------------------------------*/
void initAudio()
{
  /* Initialize the SD card
  ---------------------------------------------*/
  Serial.begin(BAUDRATE);
  while (!theSD.begin())
  {
    /* wait until SD card is mounted. */
    Serial.println("Insert SD card.");
  }

  /* Create outout directory if needed.
  ---------------------------------------------*/  
  if (theSD.exists(out_dir) == false)
  {
    Serial.println(String("Creating " + out_dir));
    theSD.mkdir(out_dir);    
  }

    /* Setting audio parameters according to the audio codec
  ---------------------------------------------*/
  if (codec == AS_CODECTYPE_MP3) 
  {
    int32_t recoding_bitrate = 96000; // recording bit rate. 96kbps fixed.
    /* Bytes per second */
    int32_t recoding_byte_per_second = (recoding_bitrate / 8);
    /* Total recording size */
    recoding_size = recoding_byte_per_second * recording_time;
    buff_size = 8000; // Buffer size for mp3 recording
    ext = ".mp3";
  }
  else if (codec == AS_CODECTYPE_WAV) 
  {
    /* Bytes per second */
    static const int32_t recoding_byte_per_second = sr *
                                                    channel *
                                                    recoding_bit_length / 8;
    /* Total recording size */
    recoding_size = recoding_byte_per_second * recording_time;
    if (sr == AS_SAMPLINGRATE_192000)
    {
      buff_size = 320000;
    }
    else
    {
      buff_size = 160000;
    }
     //80000; // Buffer size, default is 160000, for HiRes WAV recording  
    ext = ".wav";
  }
  else 
  {
    Serial.println("Uknown codec detected! Use 'AS_CODECTYPE_MP3' or 'AS_CODECTYPE_WAV' instead!");
  }

  /* To initialize the audio device
  -----------------------------------------------*/
  theAudio = AudioClass::getInstance();
  theAudio->begin(audio_attention_cb);
  if (sr == AS_SAMPLINGRATE_192000)
  {
    theAudio->setRenderingClockMode(AS_CLKMODE_HIRES); // for HiRes recording
    Serial.println("Using HiRes clock mode");
  }
  Serial.println("Initializing the Audio Library");

  theAudio->setRecorderMode(
    AS_SETRECDR_STS_INPUTDEVICE_MIC,
    gain,
    buff_size,
    is_digital
  );

  theAudio->initRecorder(
    codec, 
    "/mnt/sd0/BIN", // The location of the DSP files. Use /mnt/spif/BIN instead if you save DSP files in the SPI-Flash.
    sr,
    channel
  );
  Serial.println("Initialized the Recorder!");
}

/* To exit recording 
------------------------------------------------------------*/
void exit_recording()
{
  theAudio->closeOutputFile(myFile);
  myFile.close();
  
  theAudio->setReadyMode();
  theAudio->end();

  Serial.println("Something wrong happened. End Recording.");
}

/* To record an audio with a given file name
-------------------------------------------------------------*/
bool rec(String file_name)
{
  /* Open file for data write on SD card
  ---------------------------------------------*/
  /*
  if (theSD.exists(file_name))
  {
    Serial.println(String("Remove existing file ") + file_name);
    theSD.remove(file_name);
  }
  */  
  myFile = theSD.open(file_name, FILE_WRITE);
  
  /* Verify file open
  ---------------------------------------------*/
  if (!myFile)
    {
      Serial.println("File open error");
      return false;
    }

  Serial.println(String("Open! ") + file_name);

  /* Start recording
  ---------------------------------------------*/
  if (codec == AS_CODECTYPE_WAV) // If the audio codec is WAV, write header before starting.
  {
    theAudio->writeWavHeader(myFile);    
  }
  theAudio->startRecorder();
  Serial.println("Recording Start!");

  /* Record until the audio capture reaches recording_size
  ---------------------------------------------*/  
  err_t err;
  while (theAudio->getRecordingSize() < recoding_size)
  {
    err = theAudio->readFrames(myFile);
    
    if (err != AUDIOLIB_ECODE_OK) // If something wrong happened, stop recording
    {
      printf("File End! =%d\n",err);
      theAudio->stopRecorder();
      exit_recording();
      return false;
    }

    if (ErrEnd)  // If audio_attention_cb returns errors, stop recording
    {
      printf("Error End\n");
      theAudio->stopRecorder();
      exit_recording();
      return false;
    }
    Watchdog.kick();
  }

  /* Stop recording
  ---------------------------------------------*/  
  Serial.println("Recording finished!");
  theAudio->stopRecorder();
  sleep(1);
  theAudio->closeOutputFile(myFile);
  myFile.close();
  return true;
}

  /* Wait for recording time
  ---------------------------------------------*/  
void waitUntilRecordTime()
{
  RtcTime now = RTC.getTime();
  int target_second = recording_start_second;
  Serial.println("Wating...");

  while (now.second() != target_second)
  {
    delay(10); // check time every 10ms
    now = RTC.getTime();
    Watchdog.kick();
  }
  Serial.println("Recording time reached! Starting recording...");
}

/*---------------------------------------------------------------------------------------------*/


/* Main functions
-----------------------------------------------------------------------------------------------*/
void setup()
{
  /* For operation mode
  ---------------------------------------------*/
  Serial.begin(115200);
  delay(1000);
  Serial.println("Starting!");
  bool initial_sync = false;
  if (operation_mode == MODE_TIMELAPSE)
  {
    LowPower.begin();
    RTC.begin();
    setLowPower();
    bootcause_e bc = LowPower.bootCause();
    RtcTime rtc = RTC.getTime();
    if (bc == POR_SUPPLY || bc == POR_NORMAL || rtc.year() <= 2000 || rtc.year() >= 2100)
    {
      // Deep-sleep wakeups and watchdog resets with a valid RTC must not wait for GNSS.
      while (!setRTC(0, 0, 0)) delay(1000);
      initial_sync = true;
    }
  }
  else
  {
    Serial.println("Continuous mode: skip GNSS time sync and deep sleep.");
  }
  /* For audio recording
  ---------------------------------------------*/  
  initAudio();
  if (initial_sync && !rememberSyncDay(localDate(RTC.getTime())))
    Serial.println("Could not save initial GNSS sync date.");
  Watchdog.begin();
  Watchdog.start(wd_time);
}

bool rec_ok = true;
String file_name;
int sleep_sec;
RtcTime now;
uint32_t recording_started;

void loop()
{
  if (operation_mode == MODE_CONTINUOUS)
  {
    file_name = getContinuousFileName();
    rec_ok = rec(file_name);
  }
  else
  {
    // 指定時刻まで待機
    waitUntilRecordTime();
    
    // 録音開始
    RtcTime now = RTC.getTime();
    recording_started = now.unixtime();
    String str_now = printClock(now);
    file_name = out_dir + String("/") + str_now + ext;
    rec_ok = rec(file_name);
  }
  
  if (!rec_ok)
  {
    Serial.println("Failed recording! Restarting...");
    while (true)
    {
      delay(1000);
      Serial.println(String("Watchdog timer remains..." + (Watchdog.timeleft()/1000) + String("sec")));
    }
  }
  
  Watchdog.kick();

  if (operation_mode == MODE_TIMELAPSE)
  {
    now = RTC.getTime();
    sleep_sec = getNextAlarm(s, now);
    // Keep this exact next slot even if correction moves RTC forward or backward.
    uint32_t next_wakeup = now.unixtime() + sleep_sec;
    syncRTCOncePerDay(recording_started, next_wakeup);
    now = RTC.getTime();
    sleep_sec = (int64_t)next_wakeup - now.unixtime();
    Watchdog.kick();

    if (sleep_sec > 0)
    {
      Serial.print("Go to deep sleep...");
      LowPower.deepSleep(sleep_sec);
    }
  }
}
