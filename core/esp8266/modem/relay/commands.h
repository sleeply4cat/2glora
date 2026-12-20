#pragma once
#ifdef RX_RELAY
// One bounded session, identical payloads forwarded only once within it.
static void runRelay(unsigned sf, unsigned guard, unsigned count, unsigned mode, unsigned timeout, unsigned split) {
  if (!wifiUp || sf < 6 || sf > 8 || guard > 1000 || !count || count > 8 ||
      split > 1 || mode > 2 || timeout < 100 || timeout > 7000 || (rd32(PBUS_CMD) & 1)) {
    Serial.println("R invalid");
    return;
  }
  Hit sent[8] = {};
  unsigned used = 0;
  relayAbort = false;
  for (unsigned i = 0; i < count; ++i) {
    relayPacket.len = 0;
    relayLimit = timeout * 250;
    streamBanks(640, 0, 64, sf, true, mode);
    relayLimit = 0;
    if (!relayPacket.len || relayAbort)
      break;
    bool dup = false;
    for (unsigned j = 0; j < used; ++j)
      if (relayPacket.len == sent[j].len &&
          !memcmp(relayPacket.data, sent[j].data, relayPacket.len))
        dup = true;
    if (dup) {
      Serial.println("R duplicate");
    } else {
      unsigned start = millis();
      while (millis() - start < guard) {
        if (Serial.available() && Serial.read() == '!') {
          relayAbort = true;
          break;
        }
        delay(1);
      }
      if (relayAbort || !sendFrame(sf, split))
        break;
      sent[used++] = relayPacket;
    }
    Serial.flush();
    delay(2);
  }
  Serial.printf("R sent=%u abort=%u\r\n", used, relayAbort);
  Serial.println("Z");
}
#endif

void setup() {
  Serial.begin(115200);
  delay(20);
  banner();
}

static void handleLine(char *l); // defined below; parser first

static char line[96];
static size_t len = 0;

void loop() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      line[len] = 0;
      if (len) {
        handleLine(line); // declared below to keep the parser readable
      }
      len = 0;
      continue;
    }
    if (len + 1 < sizeof(line)) {
      line[len++] = c;
    }
  }
  ESP.wdtFeed();
}

static void handleLine(char *l) {
  char *save = nullptr;
  const char *cmd = strtok_r(l, " ", &save);
  if (!cmd)
    return;
  switch (cmd[0]) {
#ifdef RX_RELAY
  case 'R': {
    unsigned v[6] = {7, 250, 1, 0, 1500, 0};
    for (auto &x : v) {
      char *s = strtok_r(nullptr, " ", &save);
      if (s)
        x = parseHex(s);
    }
    runRelay(v[0], v[1], v[2], v[3], v[4], v[5]);
    break;
  }
#endif
  case 'y': {
    unsigned v[4] = {6, 640, 112, 0};
    for (auto &x : v) {
      char *s = strtok_r(nullptr, " ", &save);
      if (s)
        x = parseHex(s);
    }
    streamBanks(v[1], 0, v[2], v[0], true, v[3]);
    break;
  }
  case 'x': {
    unsigned v[3] = {1280, 4, 128};
    for (auto &x : v) {
      char *s = strtok_r(nullptr, " ", &save);
      if (s)
        x = parseHex(s);
    }
    streamBanks(v[0], v[1], v[2]);
    break;
  }
  case 'g': {
    char *a = strtok_r(nullptr, " ", &save), *m = strtok_r(nullptr, " ", &save);
    gain(a ? parseHex(a) : 255, m ? parseHex(m) : 0x184);
    break;
  }
  case 'j':
  case 'q':
  case 'm':
  case 'a':
  case 'r': {
    unsigned v[4] = {7, 640, 70, 16384};
    for (auto &x : v) {
      char *s = strtok_r(nullptr, " ", &save);
      if (s)
        x = parseHex(s);
    }
    receive(v[0], v[1], v[2], v[3], cmd[0] == 'a' || cmd[0] == 'm' || cmd[0] == 'j',
            cmd[0] == 'm' || cmd[0] == 'j', cmd[0] == 'q', cmd[0] == 'j');
    break;
  }
  case 'l': {
    unsigned v[4] = {256, 640, 0, 6};
    for (auto &x : v) {
      char *s = strtok_r(nullptr, " ", &save);
      if (s)
        x = parseHex(s);
    }
    live(v[0], v[1], v[2], v[3]);
    break;
  }
  case 's':
    status();
    break;
  case 'p': {
    const char *a = strtok_r(nullptr, " ", &save);
    if (a)
      peek(parseHex(a));
    break;
  }
  case 'P': {
    const char *a = strtok_r(nullptr, " ", &save);
    const char *v = strtok_r(nullptr, " ", &save);
    if (a && v) {
      const uint32_t addr = parseHex(a);
      const uint32_t val = parseHex(v);
      Serial.printf_P(PSTR("w %08x<=%08x\r\n"), addr, val); // before the read AND the write
      Serial.flush();
      poke(addr, val);
    }
    break;
  }
  case 'd': {
    const char *a = strtok_r(nullptr, " ", &save);
    const char *n = strtok_r(nullptr, " ", &save);
    if (a && n)
      dump(parseHex(a), parseHex(n));
    break;
  }
  case 'b': {
    const char *b = strtok_r(nullptr, " ", &save);
    if (b) {
      Serial.printf_P(PSTR("b %u\r\n"), parseHex(b));
      Serial.flush();
      delay(20);
      Serial.begin(parseHex(b));
    }
    break;
  }
  case 'h': {
    const char *a = strtok_r(nullptr, " ", &save);
    const char *n = strtok_r(nullptr, " ", &save);
    if (a && n)
      dumpHex(parseHex(a), parseHex(n));
    break;
  }
  case 'i':
    wifiInit();
    break;
  case 'e': {
    const char *a = strtok_r(nullptr, " ", &save);
    const char *m = strtok_r(nullptr, " ", &save);
    iqEst(a ? parseHex(a) : 1024, m ? parseHex(m) : 0);
    break;
  }
  case 'n': {
    const char *a = strtok_r(nullptr, " ", &save);
    if (a) {
      const int ch = static_cast<int>(parseHex(a));
      Serial.printf_P(PSTR("N ch=%u->%d\r\n"), wifi_get_channel(), wifi_set_channel(ch) ? ch : -1);
    }
    break;
  }
  case 't': {
    const char *a = strtok_r(nullptr, " ", &save);
    if (a)
      toneTx(parseHex(a));
    break;
  }
  case 'u': {
    const char *a = strtok_r(nullptr, " ", &save);
    if (a)
      toneTxLive(parseHex(a));
    break;
  }
  case 'T':
    toneOff();
    break;
  case 'c': {
    const char *a = strtok_r(nullptr, " ", &save);
    char *w = strtok_r(nullptr, " ", &save), *m = strtok_r(nullptr, " ", &save);
    capCapture(a ? parseHex(a) : 256, w ? parseHex(w) : 0, m ? parseHex(m) : 0);
    break;
  }
  default:
    Serial.printf_P(PSTR("?\r\n"));
    break;
  }
}
