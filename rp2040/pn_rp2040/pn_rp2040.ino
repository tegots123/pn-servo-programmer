// pn_rp2040.ino - PN Racing servo programmer test bench (Waveshare RP2040-Zero)
//
// Copies what the PN USB programmer (#500804U) does on the servo signal wire
// (captures 20-45, 44 = servo plugged into the programmer):
//   - line held LOW (0 V) while idle and while the servo powers up
//   - first request ~1.4 s after the servo gets power
//   - each request: 5 ms HIGH, frame at 9600 8N2, line stays high while the
//     servo answers, then back LOW; one request every ~300 ms
//
// Arduino IDE: board package "Raspberry Pi Pico/RP2040" (Earle Philhower),
// board "Waveshare RP2040 Zero". Serial Monitor 115200, line ending "Newline".
//
// Wiring (same signal wiring as the Hobbywing test bench):
//   GP0 (UART0 TX) --+
//   GP1 (UART0 RX) --+--[1k]-- servo signal
//   GND ---------------------- servo -  (black)
//   Power sense (optional, for "auto"):
//     servo + --[1k]--+--[1k]-- GND        (5 V -> 2.5 V)
//                     +-------- GP2
//   ONLY with a 5 V servo supply (PN programmer / USB). Never 6-7.4 V car power
//   on this divider: the RP2040 pins are not 5 V tolerant.
//   Scope (optional): servo signal --[1k]-- GP26 (ADC0). Signal must stay <= 3.3 V.
//   Power switch (optional): AQW280EH PhotoMOS relay, channel 1
//     GP3 --[470]-- pin 1 (LED +)   pin 2 (LED -) -- GND
//     RP2040 5V -- pin 8   pin 7 -- servo +       (servo - to GND)

#include <Arduino.h>
#include "hardware/gpio.h"
#include "hardware/adc.h"

static const uint8_t PIN_TX = 0;     // GP0
static const uint8_t PIN_RX = 1;     // GP1
static const uint8_t PIN_PWR = 2;    // GP2, servo power sense (divider)
static const uint8_t PIN_ADC = 26;   // GP26 = ADC0, scope input
static const uint8_t PIN_SW  = 3;    // GP3, PhotoMOS relay LED (servo power switch)
static const uint8_t PIN_MIR = 4;    // GP4, PN programmer signal in (repeater test)

// Timing, all changeable from the Serial Monitor
uint32_t firstDelayMs = 1400;  // power-on -> first request
uint32_t periodMs     = 300;   // request interval
uint32_t preMs        = 5;     // high preamble before each frame
uint32_t replyWaitMs  = 20;    // wait for the first reply byte
bool     listenHiZ    = true;  // release GP0 while listening: GP1 shares the node, so a driven GP0 would hide the reply
bool     openDrain    = true;  // like the PN programmer: only pull low, release for high
uint8_t  idleMode     = 0;     // 0 low (PN programmer), 1 high, 2 hi-Z (only listen)

enum Mode { IDLE, AUTO, POLLING };
Mode mode = AUTO;
bool powered = false;
uint32_t powerOnMs = 0, lastReqMs = 0;
uint32_t okCount = 0, reqCount = 0;
String line;

// ---------------------------------------------------------------- protocol
uint8_t sum(const uint8_t* f, size_t n) {          // over bytes 2 .. n-1
  uint8_t s = 0;
  for (size_t i = 2; i < n; i++) s += f[i];
  return (uint8_t)~s;
}

size_t buildReq(uint8_t* f, uint8_t instr, uint8_t a, uint8_t b) {
  f[0] = 0xFF; f[1] = 0xFF; f[2] = 0x01; f[3] = 0x04;
  f[4] = instr; f[5] = a; f[6] = b;
  f[7] = sum(f, 7);
  return 8;
}

// ---------------------------------------------------------------- line
void lineLow()  { gpio_set_function(PIN_TX, GPIO_FUNC_SIO); gpio_set_dir(PIN_TX, true); gpio_put(PIN_TX, 0); }
void lineHigh() { gpio_set_function(PIN_TX, GPIO_FUNC_SIO); gpio_set_dir(PIN_TX, true); gpio_put(PIN_TX, 1); }
// RP2040 pads start with a ~50k pull-DOWN enabled. Released, that pull-down
// would hold the line low against the servo's weak pull-up, so turn it off.
void lineHiZ()  { gpio_set_function(PIN_TX, GPIO_FUNC_SIO); gpio_disable_pulls(PIN_TX); gpio_set_dir(PIN_TX, false); }
void lineIdle() { if (idleMode == 0) lineLow(); else if (idleMode == 1) lineHigh(); else lineHiZ(); }

void printHex(const uint8_t* d, size_t n) {
  for (size_t i = 0; i < n; i++) Serial.printf("%02X ", d[i]);
}

// Open-drain transmit, bit-banged at 9600 8N2: a 0 bit pulls the line low, a 1
// bit releases it and the servo's own pull-up makes the high (what the PN
// programmer does - its "high" is not driven).
void odSend(const uint8_t* d, size_t n) {
  gpio_set_function(PIN_TX, GPIO_FUNC_SIO);
  gpio_disable_pulls(PIN_TX);
  gpio_put(PIN_TX, 0);
  uint32_t t0 = time_us_32(), k = 0;
  noInterrupts();
  for (size_t j = 0; j < n; j++) {
    uint16_t fr = ((uint16_t)d[j] << 1) | (3u << 9);    // start 0, 8 data LSB first, 2 stop
    for (int i = 0; i < 11; i++) {
      gpio_set_dir(PIN_TX, !((fr >> i) & 1));            // output (low) for a 0 bit
      k++;
      uint32_t target = t0 + (uint32_t)((uint64_t)k * 1000000ULL / 9600);
      while ((int32_t)(time_us_32() - target) < 0) {}
    }
  }
  interrupts();
  gpio_set_dir(PIN_TX, false);                           // released
}

// One request/answer exchange, PN programmer style. Returns reply length.
size_t exchange(const uint8_t* req, size_t n, uint8_t* rep, size_t cap, bool quiet = false) {
  if (openDrain) {
    lineHiZ();                                  // preamble: release, servo pulls up
    delay(preMs);
    while (Serial1.available()) Serial1.read();
    odSend(req, n);                             // stays released afterwards (listening)
  } else {
    lineHigh();                                 // preamble
    delay(preMs);
    while (Serial1.available()) Serial1.read();
    gpio_set_function(PIN_TX, GPIO_FUNC_UART);  // UART idles high: seamless
    Serial1.write(req, n);
    Serial1.flush();
    delayMicroseconds(1300);                    // last stop bits really out
    if (listenHiZ) lineHiZ();                   // else UART keeps driving high via the resistor
  }

  // collect echo + reply until the line goes quiet
  uint8_t buf[200]; size_t len = 0;
  uint32_t t0 = millis(), lastByte = 0;
  while (true) {
    while (Serial1.available() && len < sizeof(buf)) { buf[len++] = Serial1.read(); lastByte = millis(); }
    uint32_t now = millis();
    if (len > n && now - lastByte > 3) break;            // reply finished
    if (len <= n && now - t0 > replyWaitMs) break;       // nothing after our echo
    if (now - t0 > 200) break;
  }
  lineIdle();                                   // back low, like the PN programmer

  // find a status frame FF FF 01 len 00 ... after our own bytes
  size_t replyLen = 0;
  for (size_t i = 0; i + 5 < len; i++) {
    if (buf[i] == 0xFF && buf[i + 1] == 0xFF && buf[i + 2] == 0x01 && i + 4 + buf[i + 3] <= len &&
        buf[i + 4] == 0x00 && sum(buf + i, 4 + buf[i + 3] - 1) == buf[i + 3 + buf[i + 3]]) {
      replyLen = 4 + buf[i + 3];
      memcpy(rep, buf + i, min(replyLen, cap));
      break;
    }
  }
  if (!quiet || replyLen) {
    Serial.printf("%7lu ms  TX ", (unsigned long)(millis() - powerOnMs));
    printHex(req, n);
    if (replyLen) { Serial.print(" REPLY "); printHex(rep, replyLen); }
    else {
      bool echo = len >= n && memcmp(buf, req, n) == 0;
      Serial.printf(" no reply (%u bytes heard%s)", (unsigned)len, echo ? ", echo ok" : "");
      if (len > n) { Serial.print(": "); printHex(buf, len); }
    }
    Serial.println();
  }
  return replyLen;
}

bool pollVersion(bool quiet) {
  uint8_t req[8], rep[80];
  size_t n = buildReq(req, 0x8A, 0x00, 0x04);
  reqCount++;
  size_t r = exchange(req, n, rep, sizeof(rep), quiet);
  if (r >= 10) {
    okCount++;
    if (okCount == 1) Serial.printf(">>> SERVO ANSWERED: firmware V%02X%02X%02X <<<\n", rep[6], rep[7], rep[8]);
    return true;
  }
  return false;
}

void readBlock() {
  uint8_t req[8], rep[80];
  size_t r1 = exchange(req, buildReq(req, 0xCD, 0x00, 0x3B), rep, sizeof(rep));
  if (r1) Serial.println("  settings block 0..58 read OK");
  delay(30);
  size_t r2 = exchange(req, buildReq(req, 0xCD, 0x3B, 0x24), rep, sizeof(rep));
  if (r2 > 10) {
    Serial.print("  servo id: ");
    for (size_t i = 5; i < r2 - 1; i++) if (rep[i] >= 32 && rep[i] < 127) Serial.print((char)rep[i]);
    Serial.println();
  }
}

// ---------------------------------------------------------------- scope
// Samples the signal on GP26 and prints it as runs of (almost) constant voltage:
//   start_ms  length_ms  volts
static const size_t SCOPE_N = 16000;
uint16_t scopeBuf[SCOPE_N];

void scopeDump(size_t n, uint32_t periodUs) {
  const float k = 3.3f / 4095.0f;
  Serial.printf("--- scope: %u samples every %lu us ---\n", (unsigned)n, (unsigned long)periodUs);
  Serial.println("   start_ms   len_ms   volts");
  size_t i = 0, lines = 0;
  while (i < n && lines < 600) {
    size_t j = i + 1;
    uint32_t sumv = scopeBuf[i];
    while (j < n && abs((int)scopeBuf[j] - (int)(sumv / (j - i))) < 200) { sumv += scopeBuf[j]; j++; }  // 200 = 0.16 V
    Serial.printf("%10.3f %8.3f %6.2f\n", i * periodUs / 1000.0f, (j - i) * periodUs / 1000.0f, sumv / (j - i) * k);
    i = j; lines++;
  }
  if (i < n) Serial.println("   ... (cut, too many changes)");
  Serial.println("--- end ---");
}

void scopeRecord(size_t n, uint32_t periodUs) {
  uint32_t t = time_us_32();
  for (size_t i = 0; i < n; i++) {
    while ((int32_t)(time_us_32() - t) < 0) {}
    scopeBuf[i] = adc_read();
    t += periodUs;
  }
}

void scope(const String& a) {
  Mode keep = mode;
  mode = IDLE;
  if (a == "power") {
    Serial.println("scope: waiting for servo power on GP2 (plug it in)...");
    while (digitalRead(PIN_PWR)) { if (Serial.available()) { mode = keep; return; } }   // wait for off first
    while (!digitalRead(PIN_PWR)) { if (Serial.available()) { mode = keep; return; } }
    scopeRecord(15000, 200);               // 3 s at 5 kHz
    scopeDump(15000, 200);
  } else if (a == "boot") {
    Serial.println("scope: waiting for servo power on GP2 (plug it in)...");
    while (digitalRead(PIN_PWR)) { if (Serial.available()) { mode = keep; return; } }
    while (!digitalRead(PIN_PWR)) { if (Serial.available()) { mode = keep; return; } }
    scopeRecord(8000, 10);                 // first 80 ms at 100 kHz
    scopeDump(8000, 10);
  } else if (a == "rise") {
    // No power sense needed: start when the signal first goes above ~1 V
    // (receiver boot, or the first request), then 3 s at 5 kHz
    Serial.println("scope: waiting for the signal to rise above 1 V (power the car on)...");
    while (adc_read() > 600) { if (Serial.available()) { mode = keep; return; } }   // wait for low first
    while (adc_read() < 1240) { if (Serial.available()) { mode = keep; return; } }  // 1.0 V
    scopeRecord(15000, 200);
    scopeDump(15000, 200);
  } else if (a == "frame") {
    Serial.println("scope: waiting for a request (line high > 2 ms)...");
    uint32_t hi = 0;
    while (true) {
      if (Serial.available()) { mode = keep; return; }
      if (adc_read() > 1800) { if (!hi) hi = micros(); else if (micros() - hi > 2000) break; }   // > 1.45 V
      else hi = 0;
    }
    scopeRecord(8000, 10);                 // 80 ms at 100 kHz, from ~2 ms into the preamble
    scopeDump(8000, 10);
  } else {
    scopeRecord(15000, 200);
    scopeDump(15000, 200);
  }
  mode = keep;
}

// ---------------------------------------------------------------- repeater
// The real PN programmer's signal comes in on GP4 (through 1k). We copy it to
// the servo line open-drain style: GP0 pulls low while the programmer is low,
// and lets go while it is high (the servo's own pull-up makes the high), so the
// servo can answer at any time. Everything heard on GP1 is printed.
void mirror() {
  Serial.println("repeater: programmer (GP4) -> servo (GP0 via 680). Press Enter to stop.");
  Mode keep = mode; mode = IDLE;
  pinMode(PIN_MIR, INPUT_PULLUP);      // the programmer only pulls low (open drain)
  gpio_set_function(PIN_TX, GPIO_FUNC_SIO);
  gpio_disable_pulls(PIN_TX);
  gpio_put(PIN_TX, 0);
  while (Serial1.available()) Serial1.read();
  uint8_t buf[160]; size_t len = 0; uint32_t last = 0, frames = 0, replies = 0;
  while (!Serial.available()) {
    gpio_set_dir(PIN_TX, !gpio_get(PIN_MIR));          // output (low) while programmer is low
    while (Serial1.available() && len < sizeof(buf)) { buf[len++] = Serial1.read(); last = micros(); }
    if (len && micros() - last > 4000) {               // burst finished
      bool rep = false;
      for (size_t i = 0; i + 5 < len; i++)
        if (buf[i] == 0xFF && buf[i + 1] == 0xFF && buf[i + 2] == 0x01 && buf[i + 4] == 0x00) rep = true;
      frames++; if (rep) replies++;
      Serial.printf("%s [%u] ", rep ? "SERVO REPLY" : "heard      ", (unsigned)len);
      printHex(buf, len); Serial.println();
      len = 0;
    }
  }
  while (Serial.available()) Serial.read();
  Serial.printf("repeater stopped: %lu bursts, %lu with a servo reply\n", (unsigned long)frames, (unsigned long)replies);
  lineIdle(); mode = keep;
}

// ---------------------------------------------------------------- commands
void help() {
  Serial.println(F(
    "\nPN servo probe. Commands:\n"
    "  auto        wait for servo power on GP2, hold line low, poll after <first> ms (default)\n"
    "  go [ms]     no power sense: count down 3-2-1-GO, power the servo on at GO.\n"
    "              with <ms>: line HIGH for <ms> after GO first (like a receiver booting)\n"
    "  poll        start polling now (servo already powered)\n"
    "  stop        stop, keep line idle\n"
    "  read        read the settings block (after the servo answered)\n"
    "  first <ms>  power-on -> first request (default 1400)\n"
    "  period <ms> request interval\n"
    "  pre <ms>    high preamble\n"
    "  listen high|hiz   drive high via 1k while listening (PN-like) or release the line\n"
    "  idle low|high|hiz line between requests (low = PN programmer, hiz = just listen)\n"
    "  scope power       record the signal voltage (GP26) for 3 s from servo power-on\n"
    "  scope rise        record 3 s from the moment the signal first rises above 1 V\n"
    "  scope boot        record the first 80 ms after servo power-on, 10 us resolution\n"
    "  scope frame       record 80 ms from the next request on the line (5 ms high preamble)\n"
    "  scope now         record 3 s from now\n"
    "  pwr on|off        servo power through the relay on GP3\n"
    "  start [us] [ms]   relay power-up like the PN programmer: blip <us> (default 1000),\n"
    "                    off <ms> (default 19), then on and poll. start 0 = plain power on\n"
    "  drive od|pp       od: only pull low, release for highs (PN programmer, default)\n"
    "                    pp: drive highs too (UART)\n"
    "  mirror            repeater test: PN programmer signal on GP4 copied to the servo\n"
    "  status"));
}

void status() {
  Serial.printf("drive %s, ", openDrain ? "od" : "pp");
  Serial.printf("mode %s, first %lu ms, period %lu ms, pre %lu ms, listen %s, idle %s, power %s, %lu/%lu answered\n",
                mode == AUTO ? "auto" : mode == POLLING ? "polling" : "stopped",
                (unsigned long)firstDelayMs, (unsigned long)periodMs, (unsigned long)preMs,
                listenHiZ ? "hiz" : "high", idleMode == 0 ? "low" : idleMode == 1 ? "high" : "hiz",
                digitalRead(PIN_PWR) ? "ON" : "off", (unsigned long)okCount, (unsigned long)reqCount);
}

void startPolling(uint32_t powerAt) {
  powerOnMs = powerAt; okCount = reqCount = 0;
  lastReqMs = powerAt + firstDelayMs - periodMs;
  mode = POLLING;
}

void handle(String s) {
  s.trim();
  int sp = s.indexOf(' ');
  String c = sp < 0 ? s : s.substring(0, sp);
  String a = sp < 0 ? "" : s.substring(sp + 1);
  a.trim();
  if (c == "help") help();
  else if (c == "auto") { mode = AUTO; powered = false; lineIdle(); Serial.println("auto: plug the servo power in when you like"); }
  else if (c == "go") {
    // go         : line low before power-on (PN programmer)
    // go <ms>    : line HIGH at power-on for <ms>, then low (what the ER3C-i does
    //              while it boots: ~180 ms), first request still 1.4 s after GO
    long highMs = a.length() ? a.toInt() : 0;
    mode = IDLE;
    if (highMs > 0) lineHigh(); else lineIdle();
    Serial.printf("Line %s. Power the servo on at GO.\n", highMs > 0 ? "HIGH (receiver boot)" : "LOW");
    delay(1500);
    for (int k = 3; k > 0; k--) { Serial.printf("  %d...\n", k); delay(1000); }
    Serial.println("  GO!");
    uint32_t tGo = millis();
    if (highMs > 0) { delay(highMs); lineIdle(); Serial.printf("  line low after %ld ms\n", highMs); }
    startPolling(tGo);
  }
  else if (c == "poll") { lineIdle(); startPolling(millis() - firstDelayMs); }
  else if (c == "stop") { mode = IDLE; lineIdle(); status(); }
  else if (c == "read") readBlock();
  else if (c == "first") firstDelayMs = a.toInt();
  else if (c == "period") periodMs = max(50L, a.toInt());
  else if (c == "pre") preMs = a.toInt();
  else if (c == "listen") listenHiZ = (a == "hiz");
  else if (c == "idle") { idleMode = a == "high" ? 1 : a == "hiz" ? 2 : 0; lineIdle(); }
  else if (c == "scope") scope(a);
  else if (c == "mirror") mirror();
  else if (c == "drive") openDrain = (a != "pp");
  else if (c == "pwr") { digitalWrite(PIN_SW, a == "on"); Serial.printf("servo power switch %s\n", a == "on" ? "ON" : "OFF"); }
  else if (c == "start") {
    // switch the servo on through the relay, optionally with a short blip first
    // like the PN programmer (capture 44: on 0.03 ms, off 19 ms, then on)
    int sp2 = a.indexOf(' ');
    long blipUs = a.length() ? a.substring(0, sp2 < 0 ? a.length() : sp2).toInt() : 1000;
    long offMs  = sp2 < 0 ? 19 : a.substring(sp2 + 1).toInt();
    digitalWrite(PIN_SW, LOW);
    lineIdle();
    delay(1500);                                   // make sure the servo is really off
    if (blipUs > 0) {
      digitalWrite(PIN_SW, HIGH); delayMicroseconds(blipUs);
      digitalWrite(PIN_SW, LOW);  delay(offMs);
    }
    digitalWrite(PIN_SW, HIGH);
    Serial.printf("servo powered (blip %ld us, off %ld ms), first request in %lu ms\n", blipUs, offMs, (unsigned long)firstDelayMs);
    startPolling(millis());
  }
  else if (c == "status") status();
  else if (c.length()) Serial.println("unknown command, type help");
  if (c != "help" && c != "status" && c != "stop" && c.length()) status();
}

// ---------------------------------------------------------------- main
void setup() {
  lineLow();                                     // hold the line low from the start
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}
  pinMode(PIN_PWR, INPUT_PULLDOWN);
  pinMode(PIN_SW, OUTPUT);
  digitalWrite(PIN_SW, LOW);                     // relay off: servo unpowered
  Serial1.setTX(PIN_TX);
  Serial1.setRX(PIN_RX);
  Serial1.setFIFOSize(256);
  Serial1.begin(9600, SERIAL_8N2);               // PN programmer: 11 bit times per byte
  lineLow();                                     // take GP0 back from the UART, low
  gpio_disable_pulls(PIN_RX);
  gpio_disable_pulls(PIN_TX);                    // no pad pull-down fighting the servo's pull-up
  adc_init();
  adc_gpio_init(PIN_ADC);
  adc_select_input(0);
  Serial.println("\nPN servo probe (RP2040) - GP0/GP1 via 1k, power sense GP2");
  help();
  status();
}

void loop() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') { if (line.length()) handle(line); line = ""; }
    else if (line.length() < 80) line += ch;
  }

  bool p = digitalRead(PIN_PWR);
  if (mode == AUTO) {
    if (p && !powered) {
      delay(20);                                   // debounce the plug
      if (digitalRead(PIN_PWR)) {
        powered = true;
        Serial.println("servo power ON, line held low, first request in ~1.4 s");
        startPolling(millis());
      }
    }
    if (!p) powered = false;
  }

  if (mode == POLLING) {
    uint32_t now = millis();
    if ((int32_t)(now - lastReqMs) >= (int32_t)periodMs) {
      lastReqMs = now;
      bool ok = pollVersion(false);
      if (ok && okCount == 1) readBlock();
    }
    // power sense wired and power lost: go back to waiting
    if (powered && !p) {
      delay(20);
      if (!digitalRead(PIN_PWR)) {
        Serial.printf("servo power OFF (%lu of %lu requests answered)\n", (unsigned long)okCount, (unsigned long)reqCount);
        powered = false; mode = AUTO; lineIdle();
      }
    }
  }
}
