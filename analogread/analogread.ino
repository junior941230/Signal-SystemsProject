// analogread.ino - Arduino 端：讀取紅外光感測器並送出時間戳與 ADC 值
//
// 每行格式：micros,adc，例如 1234560,617。
// micros() 是 Arduino 實際取樣時刻，約每 70 分鐘回捲一次，由 Python 端處理。

const unsigned long SAMPLE_US = 10000UL;   // 10 ms -> 100 Hz
unsigned long next_sample;

void setup()
{
  Serial.begin(115200);
  next_sample = micros();
}

void loop()
{
  // 等到預定的取樣時刻再往下執行，然後把預定時刻往後推 10 ms。
  while ((long)(micros() - next_sample) < 0) { }
  next_sample += SAMPLE_US;

  unsigned long sample_time = micros();
  int val = analogRead(A0);
  Serial.print(sample_time);
  Serial.print(',');
  Serial.println(val);
}
