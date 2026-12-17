// ESPr One 32 + BNO055 + microSD : BSSIDによる位置推定
// 必要ライブラリ: Adafruit BNO055, Adafruit Unified Sensor
#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <Ticker.h>
#include <vector>
#include <algorithm>

// ===== 設定 =====
const char* AP_SSID = "ESP32-Locator";
const char* AP_PASS = "12345678";     // 8文字以上
const int BTN_PIN = 14, LED_PIN = 12; // ボタンは押すとHIGH
const char* LOG_CSV = "/log.csv";
const int SD_CS = 5;                  // SCK=18, MISO=19, MOSI=23
const int I2C_SDA = 21, I2C_SCL = 22;
const char* CSV = "/location.csv";    // 1行 = 番号,BSSID,RSSI,BSSID,RSSI,...

const float MOVE_TH = 0.8;            // 動きとみなす加速度 [m/s^2]
const unsigned long STILL_MS = 3000;  // この時間揺れがなければ静止
const int SCAN_COUNT = 3;             // 平均をとる回数
const int TOP_N = 10;                 // 保存・照合するAP数
const int MIN_MATCH = 3;              // 推定に必要な一致AP数

struct Ap  { String bssid; float rssi; };
struct Acc { String bssid; float sum; int cnt; };
enum Job { NONE, ESTIMATE, REGISTER };

WebServer server(80);
Adafruit_BNO055 bno(55, 0x29, &Wire); // アドレスが違う場合は 0x29
bool imuOk = false, sdOk = false;

Job job = NONE;
bool scanRunning = false, discardScan = false;
int scansDone = 0;
std::vector<Acc> acc;
std::vector<Ap> lastTop;              // 直近の結果
int currentPoint = 0;                 // 0 = 不明
int pointCount = 0;                   // 最大の番号
bool moving = false, estimated = false;
unsigned long lastMotion = 0, lastImu = 0, firstHit = 0;
int hits = 0;
String message = "";
float sdFreeMB = 0, sdTotalMB = 0;    // SDの空きと全体 [MB]

// ----- ボタン記録 -----
// 5msごとのタイマーで監視するので、SDアクセスや通信中でも取りこぼさない
const int QSIZE = 16;
struct Press { unsigned long ms; int point; };
volatile Press pressQ[QSIZE];
volatile int qHead = 0, qTail = 0;
volatile unsigned long pressCount = 0, ledOnAt = 0;
Ticker btnTicker;
int64_t timeBase = 0;                 // 現地時刻[ms] - millis()  0 = 未設定
String lastLog = "";

// 15ms続けてHIGHで「押した」、30ms続けてLOWで「離した」と判定する。
// 一度数えたら、離したと判定するまで次は数えない
void sampleButton() {
  static bool held = false;
  static int same = 0;                // 今の判定と違う状態が続いた回数
  unsigned long now = millis();
  bool high = digitalRead(BTN_PIN);

  if (high == held) same = 0;
  else if (++same >= (held ? 6 : 3)) {
    held = high;
    same = 0;
    if (held) {
      digitalWrite(LED_PIN, HIGH);
      ledOnAt = now;
      int next = (qHead + 1) % QSIZE;
      if (next != qTail) {              // 押した瞬間の推定位置も控える
        pressQ[qHead].ms = now;
        pressQ[qHead].point = currentPoint;
        qHead = next;
      }
      pressCount++;
    }
  }
  // LEDは押している間点灯(短く押しても0.2秒は点灯)
  if (!held && now - ledOnAt > 200) digitalWrite(LED_PIN, LOW);
}

// "日付,時刻" の2セル分を返す
String timeText(unsigned long ms) {
  if (!timeBase) return "未設定,起動から" + String(ms / 1000) + "秒";
  time_t t = (timeBase + ms) / 1000;
  struct tm tmv;
  gmtime_r(&t, &tmv);                 // timeBaseが現地時刻なので変換不要
  char buf[24];
  strftime(buf, sizeof(buf), "%Y-%m-%d,%H:%M:%S", &tmv);
  return String(buf);
}

void updateButton() {
  while (qTail != qHead) {
    unsigned long ms = pressQ[qTail].ms;
    int point = pressQ[qTail].point;
    qTail = (qTail + 1) % QSIZE;

    // 移動中などは、直前に推定したポイントになる
    String row = timeText(ms) + "," +
                 (point ? "ポイント" + String(point) : String("不明"));
    File f = SD.open(LOG_CSV, FILE_APPEND);
    bool ok = f;
    if (ok && f.size() == 0)          // 見出し(先頭のBOMはExcelの文字化け対策)
      f.println("\xEF\xBB\xBF日付,時刻,推定位置");
    ok = ok && f.println(row) > 0;
    if (f) f.close();
    lastLog = ok ? row : String("保存できませんでした");
  }
}

// ----- SD -----
bool parseLine(const String& line, int& id, std::vector<Ap>& aps) {
  int p = line.indexOf(',');
  if (p < 0) return false;
  id = line.substring(0, p).toInt();
  aps.clear();
  while (p >= 0) {
    int a = line.indexOf(',', p + 1);
    if (a < 0) break;
    int b = line.indexOf(',', a + 1);
    String r = line.substring(a + 1, b < 0 ? line.length() : b);
    aps.push_back({line.substring(p + 1, a), r.toFloat()});
    p = b;
  }
  return id > 0 && !aps.empty();
}

int lastPointId() {
  File f = SD.open(CSV, FILE_READ);
  if (!f) return 0;
  int maxId = 0;
  while (f.available()) {
    int id = f.readStringUntil('\n').toInt();
    if (id > maxId) maxId = id;
  }
  f.close();
  return maxId;
}

// usedBytes()は大きいカードだと時間がかかるので、起動時と保存後だけ調べる
void updateSdSpace() {
  uint64_t total = SD.totalBytes(), used = SD.usedBytes();
  sdTotalMB = total / 1048576.0;
  sdFreeMB = (total - used) / 1048576.0;
}

bool savePoint(const std::vector<Ap>& aps) {
  File f = SD.open(CSV, FILE_APPEND);
  if (!f) return false;
  String line = String(pointCount + 1);
  for (auto& a : aps) line += "," + a.bssid + "," + String(a.rssi, 1);
  bool ok = f.println(line) > 0;
  f.close();
  if (ok) {
    pointCount++;
    updateSdSpace();
  }
  return ok;
}

// ----- 照合 -----
float findRssi(const std::vector<Ap>& v, const String& b) {
  for (auto& a : v) if (a.bssid == b) return a.rssi;
  return -100;                        // 見えないAPは -100dBm 扱い
}

int matchPoint(const std::vector<Ap>& now) {
  File f = SD.open(CSV, FILE_READ);
  if (!f) return 0;
  int best = 0;
  float bestScore = 1e9;
  std::vector<Ap> ref;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    int id;
    if (!parseLine(line, id, ref)) continue;
    float sum = 0;
    int n = 0, common = 0;
    for (auto& a : now) {
      float r = findRssi(ref, a.bssid);
      if (r > -100) common++;
      sum += sq(a.rssi - r);
      n++;
    }
    for (auto& a : ref) {
      if (findRssi(now, a.bssid) <= -100) { sum += sq(a.rssi + 100); n++; }
    }
    if (common >= MIN_MATCH && sum / n < bestScore) {
      bestScore = sum / n;
      best = id;
    }
  }
  f.close();
  return best;
}

// ----- スキャン -----
void startJob(Job j) {
  job = j;
  scansDone = 0;
  acc.clear();
  discardScan = scanRunning;          // 実行中の古いスキャンは使わない
}

void addResults(int n) {
  for (int i = 0; i < n; i++) {
    String b = WiFi.BSSIDstr(i);
    bool found = false;
    for (auto& a : acc)
      if (a.bssid == b) { a.sum += WiFi.RSSI(i); a.cnt++; found = true; break; }
    if (!found) acc.push_back({b, (float)WiFi.RSSI(i), 1});
  }
}

void finishJob() {
  std::vector<Ap> aps;
  for (auto& a : acc)                 // 検出できなかった回は -100 として平均
    aps.push_back({a.bssid, (a.sum - 100.0f * (SCAN_COUNT - a.cnt)) / SCAN_COUNT});
  std::sort(aps.begin(), aps.end(), [](const Ap& x, const Ap& y) { return x.rssi > y.rssi; });
  if (aps.size() > TOP_N) aps.resize(TOP_N);
  lastTop = aps;

  if (job == REGISTER) {
    if (aps.empty()) message = "APが見つからず登録できませんでした";
    else if (savePoint(aps)) {
      currentPoint = pointCount;
      message = "ポイント" + String(pointCount) + "を登録しました";
    } else message = "SDカードに書き込めません。挿し直して再起動してください";
  } else {
    currentPoint = matchPoint(aps);
  }
  estimated = true;
  job = NONE;
}

void updateScan() {
  if (scanRunning) {
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) return;
    scanRunning = false;
    if (discardScan || job == NONE) discardScan = false;
    else if (n >= 0) {
      addResults(n);
      if (++scansDone >= SCAN_COUNT) finishJob();
    }
    WiFi.scanDelete();
  }
  if (job != NONE && !scanRunning) {
    // 非同期スキャン, 1チャンネル120ms
    scanRunning = WiFi.scanNetworks(true, false, false, 120) != WIFI_SCAN_FAILED;
  }
}

// ----- 移動/静止の判定 -----
void updateMotion() {
  unsigned long now = millis();
  if (imuOk && now - lastImu >= 50) {
    lastImu = now;
    imu::Vector<3> a = bno.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL);
    if (a.magnitude() > MOVE_TH) {
      lastMotion = now;
      if (now - firstHit > 1000) { firstHit = now; hits = 0; }
      if (++hits >= 4 && !moving) {   // 1秒内に4回で「移動」(単発の衝撃は無視)
        moving = true;
        estimated = false;
        if (job == REGISTER) message = "動いたので登録を中止しました";
        job = NONE;
      }
    }
  }
  if (now - lastMotion >= STILL_MS) {
    moving = false;
    if (!estimated && job == NONE) startJob(ESTIMATE);
  }
}

// ----- Web -----
const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html lang="ja"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 Locator</title><style>
:root{--bg:#eef2f3;--fg:#14262e;--card:#fff;--c:#00796b}
@media(prefers-color-scheme:dark){:root{--bg:#0f1b20;--fg:#e8f0f2;--card:#1a2a31;--c:#4db6ac}}
body{margin:0;padding:16px;min-height:100vh;box-sizing:border-box;background:var(--bg);color:var(--fg);font-family:sans-serif}
body.log{background:#000;color:#fff}
body.log.hit{background:#c8f7c5;color:#000}
main,nav{max-width:440px;margin:0 auto}
nav{display:flex;margin-bottom:16px}
nav button{flex:1;padding:12px;background:none;color:inherit;border:0;border-bottom:3px solid #8886;font-size:1rem}
nav button[aria-selected=true]{border-color:var(--c);font-weight:bold}
.sign{background:var(--card);border-bottom:12px solid var(--c);text-align:center;padding:24px 8px}
#pt{font-size:2.6rem;font-weight:bold;margin:8px 0}
#st{font-size:1.2rem;color:var(--c)}
table{width:100%;border-collapse:collapse;margin:8px 0 20px}
td{padding:10px 4px;border-bottom:1px solid #8886}td+td{text-align:right}
.act{display:block;width:100%;box-sizing:border-box;margin:12px 0;padding:18px;font-size:1.2rem;text-align:center;text-decoration:none;border:0;border-radius:8px;background:var(--c);color:#fff}
.act:disabled{opacity:.5}
.del{background:#b3261e}
#press{font-size:2rem;text-align:center;margin:48px 0 8px}
#last{text-align:center;margin-bottom:40px}
</style></head><body>
<nav role="tablist"><button id="t0" role="tab">位置推定</button><button id="t1" role="tab">ログ</button></nav>
<main id="p0">
<div class="sign"><div id="st">接続中</div><div id="pt">-</div><div id="info"></div><div id="sd"></div></div>
<h3>電波の強いAP（上位3つ）</h3>
<table id="top"></table>
<button id="btn" class="act">ここをポイント登録</button>
<p id="msg" role="status"></p>
</main>
<main id="p1" hidden>
<div id="press">待機中</div>
<div id="last"></div>
<a class="act" href="/log.csv" download="log.csv">ログ取得</a>
<button id="clr" class="act del">ログクリア</button>
<p id="lmsg" role="status"></p>
</main>
<script>
const $=id=>document.getElementById(id);
function tab(n){
  for(let i=0;i<2;i++){$('p'+i).hidden=i!==n;$('t'+i).setAttribute('aria-selected',i===n);}
  document.body.classList.toggle('log',n===1);
  location.hash=n?'log':'';
}
$('t0').onclick=()=>tab(0);
$('t1').onclick=()=>tab(1);
tab(location.hash==='#log'?1:0);
// ESPには時計がないので、スマホの現地時刻を送る
function sendTime(){
  fetch('/time?ms='+(Date.now()-new Date().getTimezoneOffset()*60000),{method:'POST'}).catch(()=>{});
}
sendTime();
let count=null,timer;
function flash(){
  document.body.classList.add('hit');
  $('press').textContent='ボタンが押されました';
  clearTimeout(timer);
  timer=setTimeout(()=>{document.body.classList.remove('hit');$('press').textContent='待機中';},1500);
}
async function update(){
  try{
    const d=await (await fetch('/status',{cache:'no-store'})).json();
    if(!d.time)sendTime();
    if(count!==null&&d.press!==count)flash();
    count=d.press;
    $('last').textContent=d.last?'最後の記録: '+d.last:'';
    $('st').textContent=d.state;
    $('pt').textContent=d.point?'ポイント'+d.point:'不明';
    $('info').textContent=(d.old?'前回の位置 / ':'')+'登録数 '+d.count;
    const size=m=>m>=1024?(m/1024).toFixed(2)+' GB':m.toFixed(1)+' MB';
    $('sd').textContent=d.total?'SD空き '+size(d.free)+' / '+size(d.total):'SD容量 -';
    $('top').innerHTML=d.top.map(a=>'<tr><td>'+a.b+'</td><td>'+a.r+' dBm</td></tr>').join('')||'<tr><td>まだ結果がありません</td></tr>';
    $('msg').textContent=d.msg;
    $('btn').disabled=d.busy;
  }catch(e){$('st').textContent='通信待ち';}
  setTimeout(update,400);
}
$('btn').onclick=async()=>{
  $('btn').disabled=true;
  try{await fetch('/register',{method:'POST'});}catch(e){$('msg').textContent='送れませんでした。もう一度押してください';$('btn').disabled=false;}
};
$('clr').onclick=async()=>{
  if(!confirm('log.csvを削除しますか？'))return;
  try{
    const r=await fetch('/log/clear',{method:'POST'});
    $('lmsg').textContent=r.ok?'ログを削除しました':'削除できませんでした';
  }catch(e){$('lmsg').textContent='送れませんでした。もう一度押してください';}
};
update();
</script></body></html>
)HTML";

void handleStatus() {
  String state;
  if (moving) state = "移動中";
  else if (job != NONE)
    state = String(job == REGISTER ? "登録スキャン中 " : "スキャン中 ") + (scansDone + 1) + "/" + SCAN_COUNT;
  else if (!estimated) state = "静止を確認中";
  else state = "静止中";

  String msg = message;
  if (!sdOk) msg = "SDカードを認識できません";
  else if (!imuOk) msg += " (加速度センサが未接続のため移動判定は無効)";

  String j = "{\"press\":" + String(pressCount) +
             ",\"down\":" + (digitalRead(BTN_PIN) ? "true" : "false") +
             ",\"time\":" + (timeBase ? "true" : "false") +
             ",\"last\":\"" + lastLog + "\",\"state\":\"" + state + "\",\"point\":" + currentPoint +
             ",\"old\":" + (!estimated && currentPoint ? "true" : "false") +
             ",\"count\":" + pointCount +
             ",\"free\":" + String(sdFreeMB, 1) + ",\"total\":" + String(sdTotalMB, 1) +
             ",\"busy\":" + (job == REGISTER || moving || !sdOk ? "true" : "false") +
             ",\"msg\":\"" + msg + "\",\"top\":[";
  for (size_t i = 0; i < lastTop.size() && i < 3; i++) {
    if (i) j += ",";
    j += "{\"b\":\"" + lastTop[i].bssid + "\",\"r\":" + String(lastTop[i].rssi, 1) + "}";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BTN_PIN, INPUT_PULLDOWN);
  Wire.begin(I2C_SDA, I2C_SCL);
  imuOk = bno.begin();
  sdOk = SD.begin(SD_CS);
  if (sdOk) {
    pointCount = lastPointId();
    updateSdSpace();
  }

  WiFi.mode(WIFI_AP_STA);             // AP(操作画面) + STA(スキャン)
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.println(WiFi.softAPIP());    // 通常 192.168.4.1

  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/status", handleStatus);
  server.on("/register", HTTP_POST, []() {
    if (sdOk && !moving && job != REGISTER) {
      message = "登録中です。そのまま動かないでください";
      startJob(REGISTER);
    }
    server.send(204);
  });
  server.on("/time", HTTP_POST, []() {
    int64_t ms = atoll(server.arg("ms").c_str());
    if (ms > 0) timeBase = ms - millis();
    server.send(204);
  });
  server.on("/log.csv", HTTP_GET, []() {
    server.sendHeader("Content-Disposition", "attachment; filename=log.csv");
    File f = SD.open(LOG_CSV, FILE_READ);
    if (f) {
      server.streamFile(f, "text/csv");
      f.close();
    } else if (sdOk) server.send(200, "text/csv", "");
    else server.send(500, "text/plain", "SD error");
  });
  server.on("/log/clear", HTTP_POST, []() {
    bool ok = sdOk && (!SD.exists(LOG_CSV) || SD.remove(LOG_CSV));
    if (ok) { lastLog = ""; updateSdSpace(); }
    server.send(ok ? 204 : 500);
  });
  server.begin();
  btnTicker.attach_ms(5, sampleButton);
  lastMotion = millis();
}

void loop() {
  server.handleClient();
  updateButton();
  updateMotion();
  updateScan();
  delay(2);
}
