#include <SPI.h>
#include <SD.h>//要ダウンロード
#include <Wire.h>
#include <RTClib.h>//要ダウンロード

const int chipSelect = 10;
const int buttonPin = 7;
const int ledPin = 8;

RTC_PCF8523 rtc;
char daysOfTheWeek[7][12] = {"Sunday", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday"};

File dataFile;

String Modeinput = "record";

bool lastButtonState;

bool transferDone = false;

void setup() {

  Serial.begin(9600);

  pinMode(buttonPin, INPUT_PULLUP);
  pinMode(ledPin, OUTPUT);

  // SDカード初期化
  if (!SD.begin(chipSelect)) {
    Serial.println("SD init failed!");
    while (1);
  }

    // RTC初期化
  if (!rtc.begin()) {
    Serial.println("PCF8523 not found!");
    while (1);
  }

  // CSVファイル作成
  // 起動時に古いファイルを削除
/*if (SD.exists("log.csv")) {
  SD.remove("log.csv");
  Serial.println("Old log.csv deleted");
}

// 新しいファイルを作成
dataFile = SD.open("log.csv", FILE_WRITE);

if (dataFile) {
  dataFile.println("date,time");
  dataFile.close();
  Serial.println("New log.csv created");
}
else {
  Serial.println("cannot create log.csv");
}*/

  // 現在のボタン状態を保存
  lastButtonState = digitalRead(buttonPin);

  Serial.println("Ready");

#ifndef ESP8266
  while (!Serial); // wait for serial port to connect. Needed for native USB
#endif

  if (! rtc.begin()) {
    Serial.println("Couldn't find RTC");
    Serial.flush();
    while (1) delay(10);
  }

  if (! rtc.initialized() || rtc.lostPower()) {
    Serial.println("RTC is NOT initialized, let's set the time!");
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }
  rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  rtc.start();

  float drift = 43;
  float period_sec = (7 * 86400);
  float deviation_ppm = (drift / period_sec * 1000000);
  float drift_unit = 4.34;
  int offset = round(deviation_ppm / drift_unit);

}

void loop(){
  if (Serial.available() > 0) {

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  // RECORD + RTC同期
  if (cmd.startsWith("record,")) {

    int year;
    int month;
    int day;
    int hour;
    int minute;
    int second;

    sscanf(
      cmd.c_str(),
      "record,%d,%d,%d,%d,%d,%d",
      &year,
      &month,
      &day,
      &hour,
      &minute,
      &second
    );

    rtc.adjust(DateTime(
      year,
      month,
      day,
      hour,
      minute,
      second
    ));

    Modeinput = "record";
    transferDone = false;

    Serial.println("RTC SET");
  }

  // SENDモード
  else if (cmd == "send") {

    Modeinput = "send";
    transferDone = false;

    Serial.println("SEND MODE");
  }
}

  if (Modeinput == "record") {  // recordモード
    bool currentButtonState = digitalRead(buttonPin);

    // ボタン押下中はLED点灯
    if (currentButtonState == LOW) {
      digitalWrite(ledPin, LOW);
    }
    else {
      digitalWrite(ledPin, HIGH);
    }

    // HIGH→LOWになった瞬間だけログ記録
    if (lastButtonState == HIGH && currentButtonState == LOW) {

      DateTime date = rtc.now();
      DateTime now (date + TimeSpan(0,0,0,6));

      char dataString[30];

      sprintf(dataString,
        "%04d/%02d/%02d,%02d:%02d:%02d",
        now.year(),
        now.month(),
        now.day(),
        now.hour(),
        now.minute(),
        now.second());

      dataFile = SD.open("log.csv", FILE_WRITE);

      if (dataFile) {
        dataFile.println(dataString);
        dataFile.close();

        Serial.print("Saved: ");
        Serial.println(dataString);
      }
      else {
        Serial.println("error opening log.csv");
      }
    }

    // 現在の状態を次回用に保存
    lastButtonState = currentButtonState;

    delay(50);  // チャタリング対策(不要かも)
  }
  else if (Modeinput == "send") {  // sendモード
    // 既に転送済みなら何もしない
    if (transferDone) {
      return;
    }

    // ボタンが押されるまで待機
    if (digitalRead(buttonPin) == HIGH) {

      File logFile = SD.open("log.csv");
      digitalWrite(ledPin, HIGH);

      if (!logFile) {
        Serial.println("File Error");
        return;
      }
      else{
        digitalWrite(ledPin, HIGH);
      }

    // ヘッダ(date,time)を読み飛ばす
    logFile.readStringUntil('\n');

    while (logFile.available()) {

      String date = logFile.readStringUntil(',');
      String time = logFile.readStringUntil('\n');

      date.trim();
      time.trim();

      // Data Streamerへ送信
      Serial.print(date);
      Serial.print(",");
      Serial.print(time);
      Serial.print("\n");

      delay(50);
    }

    logFile.close();
    digitalWrite(ledPin, LOW);

    // 転送完了通知
    //Serial.println("finish");

      // CSVファイル作成
    // 転送後に古いファイルを削除
    if (SD.exists("log.csv")) {
      SD.remove("log.csv");
      //Serial.println("Old log.csv deleted");
    }

    // 新しいファイルを作成
    dataFile = SD.open("log.csv", FILE_WRITE);

    if (dataFile) {
      dataFile.println("date,time");
      dataFile.close();
      //Serial.println("New log.csv created");
    }
    else {
      Serial.println("cannot create log.csv");
    }
    

    // 再送防止
    transferDone = true;
  }
  }

}
