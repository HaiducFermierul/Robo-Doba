// Test_Microfon - arată doar ce aude senzorul de sunet, fără nimic altceva.
// Senzorul: AO (sau DO) -> pinul TRIG de pe header-ul Ultrasonic (= A0).
// Deschideți Tools -> Serial Monitor (sau Serial Plotter), la 115200.
//   nivel = nivelul de repaus al senzorului (0..1023)
//   varf  = cât de mult se schimbă sunetul în ultimele 50 ms (liniște = mic, lovitură = mare)

const uint8_t MIC = A0;

void setup() {
  Serial.begin(115200);
  pinMode(MIC, INPUT);
}

void loop() {
  int mn = 1023, mx = 0, n = 0;
  long sum = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 50) {
    int v = analogRead(MIC);
    if (v < mn) mn = v;
    if (v > mx) mx = v;
    sum += v;
    n++;
  }
  Serial.print("nivel:");
  Serial.print(sum / n);
  Serial.print(" varf:");
  Serial.println(mx - mn);
}
