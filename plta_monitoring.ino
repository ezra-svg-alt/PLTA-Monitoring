/*
- =====================================================================
-  TUGAS RANCANG PLTA - Monitoring Daya (ESP32 + INA219 + LCD I2C + Web)
- =====================================================================
-  Jalur 1 (ukur) : Flow Generator -> INA219 (high side) -> Step-Up -> Beban
-  Jalur 2 (catu) : Baterai -> ESP32 (VIN) -> LCD I2C
 *
-  Pin  : SDA = GPIO21, SCL = GPIO22 (INA219 0x40, LCD 0x27/0x3F otomatis)
-  Mode : Access Point Lokal (SSID: PLTA-Monitor, Pass: 12345678, IP: 192.168.4.1)
- =====================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_INA219.h>
#include <LiquidCrystal_I2C.h>
#include <esp_system.h>

// ------------------------- KONFIGURASI -------------------------------
#define AP_SSID       "PLTA-Monitor"     // nama Wi-Fi yang dipancarkan ESP32
#define AP_PASS       "12345678"         // password Wi-Fi ESP32
#define HOSTNAME      "plta"             // akses juga via http://plta.local

#define SDA_PIN       21
#define SCL_PIN       22
#define INA_ADDR      0x40

#define PUB_MS        500     // periode publikasi data (LCD + web memakai data yang sama)
#define SAMPLE_MS     100     // periode baca INA219 (dirata-rata 8 sampel)
#define SNAP_MS       5000    // lama perata-rataan "Simpan Titik Uji"
#define TARE_MS       2000    // lama kalibrasi nol arus standby Step-Up
#define TEST_SEC      600     // uji keandalan 10 menit
#define TEST_STEP     120     // log tiap 2 menit

#define VMIN_STEPUP   1.5f    // ambang V_in minimum modul Step-Up (cek datasheet modul)
#define I_WARN_MA     900.0f  // peringatan arus mendekati batas kalibrasi 1 A
#define I_DEADBAND_MA 0.5f    // arus bersih di bawah ini dianggap 0 (redam riak standby)

// Kalibrasi INA219: pilih salah satu
#define INA_CAL()     ina.setCalibration_32V_1A()
// #define INA_CAL()  ina.setCalibration_16V_400mA()
// #define INA_CAL()  ina.setCalibration_32V_2A()

// ---------------------------- OBJEK ----------------------------------
Adafruit_INA219 ina(INA_ADDR);
LiquidCrystal_I2C *lcd = nullptr;
WebServer server(80);
Preferences prefs;
SemaphoreHandle_t mtx;
bool lcdOk = false;
bool apMode = true;
volatile uint32_t wifiDrops = 0;
uint32_t dropsAtStart = 0, errAtStart = 0;

struct Snap { char l[12]; float v, i, p; };
struct Cal  { float vi, vm, ii, im; };
struct TRow { uint16_t s; float v, i, p; int8_t rssi; uint8_t wf; };

struct State {
  uint32_t seq;
  float v, i, iraw, iOffset, p;
  bool ok;
  float vmax, imax, pmax, mwh;
  char alert[56];
  uint32_t inaErr;
  // kalibrasi nol standby Step-Up
  bool tareReq, tareBusy;
  // titik uji
  bool snapReq, snapBusy;
  char snapLabel[12];
  Snap snaps[12]; uint8_t nSnap;
  // kalibrasi multimeter
  Cal cals[10]; uint8_t nCal;
  // uji 10 menit
  bool tRun, tDone, tPass;
  uint32_t tT0; uint16_t tEl, tNext;
  TRow rows[8]; uint8_t nRows;
};
State G;

#define LOCK()   xSemaphoreTake(mtx, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(mtx)

// ---------------------------- HALAMAN WEB ----------------------------
const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html><html lang="id"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Monitoring Daya PLTA</title>
<style>
:root{--bg:#f4f6f8;--cd:#ffffff;--sub:#f8fafc;--tx:#1b2430;--mu:#5f6c7b;--bd:#dde3ea;--ok:#1a8f4c;--okbg:#eaf7f0;--wr:#b87400;--wrbg:#fef6e6;--er:#c62828;--erbg:#fdecec;--ac:#1f6feb;--acbg:#eef4ff}
@media(prefers-color-scheme:dark){:root{--bg:#0f141a;--cd:#18202a;--sub:#131a22;--tx:#e6edf3;--mu:#8b98a7;--bd:#2a3542;--okbg:#132a1e;--wrbg:#2b2111;--erbg:#2d1517;--acbg:#152238}}
*{box-sizing:border-box}
body{margin:0;font:14.5px/1.5 system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--tx)}
.w{max-width:960px;margin:auto;padding:18px 16px 32px}
.hdr{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:flex-start;gap:10px;margin-bottom:14px;padding-bottom:12px;border-bottom:1px solid var(--bd)}
h1{font-size:21px;margin:0 0 3px;letter-spacing:-.2px}
.sub{color:var(--mu);font-size:13px}
.pill{display:inline-flex;align-items:center;gap:6px;padding:5px 11px;border-radius:999px;font-size:12.5px;font-weight:600;border:1px solid var(--bd);background:var(--cd)}
.pill.ok{color:var(--ok);background:var(--okbg);border-color:transparent}
.pill.wr{color:var(--wr);background:var(--wrbg);border-color:transparent}
.pill.er{color:var(--er);background:var(--erbg);border-color:transparent}
.g{display:grid;grid-template-columns:repeat(3,1fr);gap:12px;margin-bottom:12px}
.c{background:var(--cd);border:1px solid var(--bd);border-radius:12px;padding:15px 16px;margin-bottom:12px;box-shadow:0 1px 2px rgba(0,0,0,.03)}
.g .c{margin:0;position:relative;overflow:hidden}
.g .c::before{content:"";position:absolute;top:0;left:0;right:0;height:3.5px}
.c-v::before{background:#1f6feb}.c-i::before{background:#c47f00}.c-p::before{background:#1a8f4c}
.m-lbl{display:block;font-size:12.5px;font-weight:600;color:var(--tx);margin-bottom:4px}
.m-val{font-size:30px;font-weight:700;font-variant-numeric:tabular-nums;letter-spacing:-.5px}
.m-unit{font-size:15px;font-weight:600;color:var(--mu);margin-left:2px}
.m-hint{display:block;font-size:11.5px;color:var(--mu);margin-top:5px;line-height:1.35}
.al{display:flex;align-items:center;gap:8px;padding:10px 14px;border-radius:10px;margin-bottom:14px;font-weight:600;font-size:13.5px;border:1px solid var(--bd);background:var(--cd)}
.al.ok{color:var(--ok);background:var(--okbg);border-color:rgba(26,143,76,.25)}
.al.wr{color:var(--wr);background:var(--wrbg);border-color:rgba(196,127,0,.25)}
.al.er{color:var(--er);background:var(--erbg);border-color:rgba(198,40,40,.25)}
.chd{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:6px;margin-bottom:4px}
h2{font-size:15.5px;margin:0;font-weight:700}
.tag{font-size:11.5px;font-weight:600;color:var(--ac);background:var(--acbg);padding:3px 9px;border-radius:6px}
.desc{color:var(--mu);font-size:13px;margin:0 0 12px}
.info-strip{display:flex;flex-wrap:wrap;gap:14px;background:var(--sub);border:1px solid var(--bd);border-radius:8px;padding:8px 12px;margin-bottom:10px;font-size:13px}
.ctrl{display:flex;flex-wrap:wrap;align-items:flex-end;gap:8px;margin-bottom:8px}
.fld{display:flex;flex-direction:column;gap:3px}
.fld label{font-size:11.5px;font-weight:600;color:var(--mu)}
input{padding:7px 10px;border:1px solid var(--bd);border-radius:7px;width:125px;font-size:13.5px;background:var(--cd);color:var(--tx);font-variant-numeric:tabular-nums}
input:focus{outline:2px solid var(--ac);border-color:transparent}
button{background:var(--ac);color:#fff;border:0;border-radius:7px;padding:8px 13px;font-size:13.5px;font-weight:600;cursor:pointer;transition:opacity .15s}
button:hover{opacity:.9}button.s{background:var(--mu)}button:disabled{opacity:.55;cursor:wait}
.btn-link{text-decoration:none;display:inline-block}
canvas{width:100%;height:210px;display:block;background:var(--sub);border:1px solid var(--bd);border-radius:8px}
.lg{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:8px;margin-top:8px;font-size:12.5px;color:var(--mu)}
.lg-items{display:flex;flex-wrap:wrap;gap:12px}
.lg i{display:inline-block;width:10px;height:10px;border-radius:3px;margin-right:5px;vertical-align:middle}
.st{display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:8px;margin-bottom:12px}
.st-box{background:var(--sub);border:1px solid var(--bd);border-radius:8px;padding:8px 10px}
.st-box span{display:block;color:var(--mu);font-size:11.5px;margin-bottom:2px}
.st-box b{font-size:14.5px;font-variant-numeric:tabular-nums}
.tbl-wrap{overflow-x:auto;margin-top:10px;border:1px solid var(--bd);border-radius:8px}
table{width:100%;border-collapse:collapse;font-size:13px;font-variant-numeric:tabular-nums}
th{background:var(--sub);color:var(--mu);font-weight:600;font-size:12px;text-transform:uppercase;letter-spacing:.3px}
td,th{border-bottom:1px solid var(--bd);padding:8px 10px;text-align:left}
tr:last-child td{border-bottom:0}
.num{text-align:right}
.empty{text-align:center;color:var(--mu);padding:14px;font-style:italic}
.ok{color:var(--ok);font-weight:600}.wr{color:var(--wr);font-weight:600}.er{color:var(--er);font-weight:600}
.pg-wrap{background:var(--sub);border:1px solid var(--bd);border-radius:999px;height:10px;overflow:hidden;margin:8px 0 10px}
.pg-bar{height:100%;width:0%;background:var(--ac);transition:width .4s ease}
.res-box{background:var(--sub);border:1px solid var(--bd);border-radius:8px;padding:10px 12px;margin-top:8px;font-size:13.5px;font-weight:600}
.note{color:var(--mu);font-size:12px;margin-top:6px;line-height:1.4}
@media(max-width:640px){.g{grid-template-columns:1fr}.m-val{font-size:26px}}
</style></head><body><div class="w">

<div class="hdr">
  <div>
    <h1>Monitoring Daya PLTA Mikrohidro</h1>
    <div class="sub">Jalur Ukur: Flow Generator &rarr; Sensor INA219 (High-Side) &rarr; DC-DC Step-Up &rarr; Beban</div>
  </div>
  <div id="conn" class="pill wr">&#9679; Menghubungkan...</div>
</div>

<div class="g">
  <div class="c c-v">
    <span class="m-lbl">Tegangan Generator (V<sub>gen</sub>)</span>
    <div><span class="m-val" id="v">--</span><span class="m-unit">V</span></div>
    <span class="m-hint">Tegangan mentah turbin sebelum masuk modul Step-Up</span>
  </div>
  <div class="c c-i">
    <span class="m-lbl">Arus Beban Aktual (I<sub>aktual</sub>)</span>
    <div><span class="m-val" id="i">--</span><span class="m-unit">mA</span></div>
    <span class="m-hint">Arus terbaca INA219 dikurangi arus standby Step-Up</span>
  </div>
  <div class="c c-p">
    <span class="m-lbl">Daya Bangkitan Aktual (P<sub>aktual</sub>)</span>
    <div><span class="m-val" id="p">--</span><span class="m-unit">mW</span></div>
    <span class="m-hint">Daya listrik bersih ke beban (P = V<sub>gen</sub> &times; I<sub>aktual</sub>)</span>
  </div>
</div>

<div id="al" class="al">Memuat status sistem...</div>

<div class="c">
  <div class="chd">
    <h2>Grafik Tren Pengukuran Real-Time</h2>
    <span class="tag">Interval 1 dtk &bull; 2 Menit Terakhir</span>
  </div>
  <p class="desc">Memantau kestabilan tegangan, arus, dan daya secara langsung saat bukaan katup debit atau beban uji diubah.</p>
  <canvas id="ch" width="880" height="240"></canvas>
  <div class="lg">
    <div class="lg-items">
      <span><i style="background:#1f6feb"></i>Tegangan V (maks <b id="mv">-</b> V)</span>
      <span><i style="background:#c47f00"></i>Arus I (maks <b id="mi">-</b> mA)</span>
      <span><i style="background:#1a8f4c"></i>Daya P (maks <b id="mp">-</b> mW)</span>
    </div>
    <span>Sumbu waktu: 2 menit lalu &rarr; Sekarang</span>
  </div>
</div>

<div class="c">
  <div class="chd">
    <h2>Kompensasi Arus Standby Step-Up (Auto-Zero)</h2>
    <span class="tag">Kalibrasi Nol Tanpa Beban</span>
  </div>
  <p class="desc">Mengeliminasi konsumsi arus diam (quiescent current) internal modul DC-DC Step-Up saat tanpa beban agar pembacaan daya beban murni akurat.</p>
  <div class="info-strip">
    <div>Arus mentah INA219: <b id="iraw">-</b> mA</div>
    <div>Offset standby aktif: <b id="ioff">-</b> mA</div>
  </div>
  <div class="ctrl">
    <button id="btare" onclick="tare()">Auto Nol (Tanpa Beban)</button>
    <div class="fld">
      <label for="offin">Atau isi manual (mA)</label>
      <input id="offin" type="number" step="0.1" min="0" placeholder="mis. 32.0">
    </div>
    <button onclick="setOff()">Set Offset</button>
    <button class="s" onclick="setOff(0)">Reset 0</button>
  </div>
  <div class="note">Petunjuk: Lepas beban uji pada output Step-Up terlebih dahulu, lalu tekan <b>Auto Nol</b> (2 detik) untuk menyimpan offset otomatis.</div>
</div>

<div class="c">
  <div class="chd">
    <h2>Ringkasan Statistik &amp; Status Perangkat</h2>
    <span class="tag">Sinkron LCD I2C 16x2</span>
  </div>
  <p class="desc">Rekap nilai puncak selama pengujian serta indikator keandalan komunikasi ESP32 dan kesesuaian sampel dengan layar LCD.</p>
  <div class="st">
    <div class="st-box"><span>Tegangan Maksimum</span><b id="vmax">-</b> V</div>
    <div class="st-box"><span>Arus Maksimum</span><b id="imax">-</b> mA</div>
    <div class="st-box"><span>Daya Puncak</span><b id="pmax">-</b> mW</div>
    <div class="st-box"><span>Total Energi</span><b id="mwh">-</b> mWh</div>
    <div class="st-box"><span>Nomor Sampel (LCD)</span>#<b id="seq">-</b></div>
    <div class="st-box"><span>Latensi Web</span><b id="lat">-</b> ms</div>
    <div class="st-box"><span>Sinyal Wi-Fi</span><b id="rssi">-</b></div>
    <div class="st-box"><span>Wi-Fi Terputus</span><b id="drops">-</b> kali</div>
    <div class="st-box"><span>Waktu Operasi (Uptime)</span><b id="up">-</b></div>
    <div class="st-box"><span>Reset Terakhir</span><b id="rst">-</b></div>
    <div class="st-box"><span>IP Web Server</span><b id="ip">-</b></div>
  </div>
  <div class="ctrl" style="margin-bottom:0">
    <button class="s" onclick="rs('stat')">Reset Statistik</button>
    <a class="btn-link" href="/csv"><button>Unduh Data Pengujian (.CSV)</button></a>
  </div>
</div>

<div class="c">
  <div class="chd">
    <h2>1. Pengujian Variasi Bukaan Katup (Rata-Rata 5 Detik)</h2>
    <span class="tag">Verifikasi TR.2 #2</span>
  </div>
  <p class="desc">Merekam nilai rata-rata V, I, dan P selama 5 detik pada setiap bukaan katup untuk membuktikan kenaikan daya proporsional terhadap debit air.</p>
  <div class="ctrl">
    <button id="bs_kecil" onclick="snap('kecil')">Simpan: Bukaan Kecil</button>
    <button id="bs_sedang" onclick="snap('sedang')">Simpan: Bukaan Sedang</button>
    <button id="bs_penuh" onclick="snap('penuh')">Simpan: Bukaan Penuh</button>
    <button class="s" onclick="rs('snap')">Hapus Tabel</button>
  </div>
  <div class="tbl-wrap">
    <table>
      <thead><tr><th>Variasi Bukaan</th><th class="num">Tegangan V<sub>gen</sub> (V)</th><th class="num">Arus Aktual (mA)</th><th class="num">Daya Aktual (mW)</th></tr></thead>
      <tbody id="tsn"></tbody>
    </table>
  </div>
</div>

<div class="c">
  <div class="chd">
    <h2>2. Kalibrasi Sensor INA219 vs Multimeter Digital</h2>
    <span class="tag">Verifikasi TR.2 #4 &bull; Syarat Galat &le; 5%</span>
  </div>
  <p class="desc">Membandingkan pembacaan sensor INA219 dengan alat ukur standar (Multimeter Digital) secara bersamaan untuk menghitung persentase galat (error).</p>
  <div class="ctrl">
    <div class="fld">
      <label for="mm">Tegangan Multimeter (V)</label>
      <input id="mm" type="number" step="0.001" placeholder="mis. 11.91">
    </div>
    <div class="fld">
      <label for="imm">Arus Multimeter (mA, opsional)</label>
      <input id="imm" type="number" step="0.1" placeholder="mis. 71.0">
    </div>
    <button onclick="cal()">Catat Kalibrasi</button>
    <button class="s" onclick="rs('cal')">Hapus Tabel</button>
  </div>
  <div class="tbl-wrap">
    <table>
      <thead><tr><th>#</th><th class="num">V INA219 (V)</th><th class="num">V Multi (V)</th><th class="num">Galat V</th><th class="num">I INA219 (mA)</th><th class="num">I Multi (mA)</th><th class="num">Galat I</th></tr></thead>
      <tbody id="tcl"></tbody>
    </table>
  </div>
</div>

<div class="c">
  <div class="chd">
    <h2>3. Uji Keandalan Operasi Berbeban 10 Menit</h2>
    <span class="tag">Verifikasi TR.2 #7 &bull; Log Tiap 2 Menit</span>
  </div>
  <p class="desc">Menguji ketahanan sistem pembangkit dan monitoring secara kontinu selama 600 detik dalam kondisi berbeban tanpa hang maupun putus koneksi Wi-Fi.</p>
  <div class="ctrl">
    <button onclick="tst('start')">Mulai Uji 10 Menit</button>
    <button class="s" onclick="tst('stop')">Hentikan</button>
  </div>
  <div id="tst" style="font-size:13.5px;font-weight:600">Status: Belum dijalankan</div>
  <div class="pg-wrap"><div id="pg" class="pg-bar"></div></div>
  <div class="tbl-wrap">
    <table>
      <thead><tr><th>Waktu (Detik)</th><th class="num">V<sub>gen</sub> (V)</th><th class="num">I<sub>aktual</sub> (mA)</th><th class="num">P<sub>aktual</sub> (mW)</th><th class="num">Sinyal</th><th>Status Wi-Fi</th></tr></thead>
      <tbody id="ttb"></tbody>
    </table>
  </div>
</div>

<div class="c">
  <div class="chd">
    <h2>4. Kalkulator Efisiensi Hidrolik (P<sub>hid</sub> = &rho;&middot;g&middot;Q&middot;h)</h2>
    <span class="tag">Analisis Konversi Energi</span>
  </div>
  <p class="desc">Menghitung daya hidrolik teoretis aliran air berdasarkan debit (Q) dan ketinggian jatuh air (head, h), serta efisiensi total sistem (&eta; = P<sub>aktual</sub> / P<sub>hid</sub>).</p>
  <div class="ctrl">
    <div class="fld">
      <label for="q">Debit Air Q (L/menit)</label>
      <input id="q" type="number" step="0.01" oninput="hid()" placeholder="mis. 6.50">
    </div>
    <div class="fld">
      <label for="h">Ketinggian Head h (m)</label>
      <input id="h" type="number" step="0.01" oninput="hid()" placeholder="mis. 1.20">
    </div>
  </div>
  <div id="hr" class="res-box">Masukkan nilai Debit (Q) dan Head (h) untuk menghitung daya hidrolik &amp; efisiensi sistem.</div>
  <div class="note">Keterangan: &rho; = 997 kg/m&sup3;, g = 9,81 m/s&sup2;. P<sub>listrik</sub> diambil langsung dari pembacaan daya aktual sensor INA219.</div>
</div>

</div>
<script>
const $=i=>document.getElementById(i),f=(x,d)=>Number(x).toFixed(d),N=240,S={v:[],i:[],p:[]};
let pb=0,initOff=false;
async function J(u){const c=new AbortController();const t=setTimeout(()=>c.abort(),3000);
 try{const r=await fetch(u,{cache:'no-store',signal:c.signal});return await r.json()}finally{clearTimeout(t)}}
function draw(){const c=$('ch'),x=c.getContext('2d'),w=c.width,h=c.height,pad=10;x.clearRect(0,0,w,h);
 x.strokeStyle='#8b98a738';x.lineWidth=1;x.setLineDash([4,4]);
 for(let k=1;k<4;k++){const y=pad+(h-2*pad)*k/4;x.beginPath();x.moveTo(0,y);x.lineTo(w,y);x.stroke()}
 x.setLineDash([]);
 const col={v:'#1f6feb',i:'#c47f00',p:'#1a8f4c'};
 for(const k of['v','i','p']){const a=S[k];if(a.length<2)continue;const m=Math.max(...a,0.001)*1.12;
  x.beginPath();x.strokeStyle=col[k];x.lineWidth=2.4;
  a.forEach((y,n)=>{const X=n*(w/(N-1)),Y=(h-pad)-(y/m)*(h-2*pad);n?x.lineTo(X,Y):x.moveTo(X,Y)});x.stroke();
  $('m'+k).textContent=f(m/1.12,k=='v'?2:0)}}
function hid(){const q=parseFloat($('q').value),h=parseFloat($('h').value);
 if(!(q>0&&h>0)){$('hr').textContent='Masukkan nilai Debit (Q) dan Head (h) untuk menghitung daya hidrolik & efisiensi sistem.';return}
 const ph=997*9.81*(q/60000)*h,pe=parseFloat($('p').textContent)/1000;
 $('hr').textContent='Daya Hidrolik (P_hid) = '+f(ph*1000,1)+' mW   |   Efisiensi Total (\u03B7) = '+(isNaN(pe)?'-':f(pe/ph*100,1))+' %'}
const fm=s=>Math.floor(s/3600)+'j '+Math.floor(s%3600/60)+'m '+s%60+'d';
async function tick(){const t0=performance.now();
 try{const d=await J('/data');
  const cn=$('conn');cn.innerHTML='&#9679; Terhubung ('+d.ip+')';cn.className='pill ok';
  $('lat').textContent=Math.round(performance.now()-t0);
  $('v').textContent=f(d.v,2);$('i').textContent=f(d.i,1);$('p').textContent=f(d.p,0);
  $('iraw').textContent=f(d.iraw,1);$('ioff').textContent=f(d.ioff,1);
  if(!initOff){$('offin').value=f(d.ioff,1);initOff=true}
  const b=$('btare');
  if(d.tb){b.disabled=true;b.textContent='Mengukur (2 dtk)...'}
  else if(b.disabled){b.disabled=false;b.textContent='Auto Nol (Tanpa Beban)';$('offin').value=f(d.ioff,1)}
  for(const k of['v','i','p']){S[k].push(d[k]);if(S[k].length>N)S[k].shift()}
  draw();
  $('vmax').textContent=f(d.vmax,2);$('imax').textContent=f(d.imax,1);$('pmax').textContent=f(d.pmax,0);$('mwh').textContent=f(d.mwh,2);
  $('seq').textContent=d.seq;$('rssi').textContent=d.rssi===0?'Mode AP':d.rssi+' dBm';$('drops').textContent=d.drops;$('up').textContent=fm(d.up);
  $('rst').textContent=d.rst;$('ip').textContent=d.ip;
  const a=$('al');
  if(d.alert){a.textContent='Status: '+d.alert;a.className='al '+(d.ok?'wr':'er')}
  else{a.textContent='Status: Normal \u2014 Sistem pembangkit dan monitoring beroperasi stabil';a.className='al ok'}
  if(pb&&!d.sb){loadSnaps();['kecil','sedang','penuh'].forEach(k=>{const btn=$('bs_'+k);btn.disabled=false;btn.textContent='Simpan: Bukaan '+k[0].toUpperCase()+k.slice(1)})}
  pb=d.sb;hid();
 }catch(e){const cn=$('conn');cn.innerHTML='&#9679; Terputus dari ESP32';cn.className='pill er'}}
async function loop(){await tick();setTimeout(loop,1000)}
async function tare(){const b=$('btare');b.disabled=true;b.textContent='Mengukur (2 dtk)...';
 const r=await J('/offset?mode=auto');if(!r.ok){b.disabled=false;b.textContent='Auto Nol (Tanpa Beban)';alert('Sensor error atau sedang mengukur')}}
async function setOff(v){const val=(v!==undefined)?v:parseFloat($('offin').value);
 if(isNaN(val)||val<0)return;$('offin').value=f(val,1);await J('/offset?val='+val)}
async function loadSnaps(){try{const a=await J('/snaps');
 $('tsn').innerHTML=a.map(r=>`<tr><td><b>${r.l.toUpperCase()}</b></td><td class="num">${f(r.v,2)}</td><td class="num">${f(r.i,1)}</td><td class="num">${f(r.p,1)}</td></tr>`).join('')||'<tr><td colspan="4" class="empty">Belum ada titik uji tersimpan. Pilih salah satu bukaan katup di atas.</td></tr>'}catch(e){}}
async function snap(l){const r=await J('/snap?label='+l);if(!r.ok)alert('Sedang merekam titik uji lain atau tabel sudah penuh (maks 12)');
 else{const btn=$('bs_'+l);if(btn){btn.disabled=true;btn.textContent='Merekam 5 dtk...'}setTimeout(loadSnaps,5600)}}
async function loadCal(){try{const a=await J('/cals');
 $('tcl').innerHTML=a.map((r,n)=>`<tr><td>${n+1}</td><td class="num">${f(r.vi,3)}</td><td class="num">${f(r.vm,3)}</td><td class="num ${r.e<=5?'ok':'er'}">${f(r.e,2)}% ${r.e<=5?'(Lulus)':'(Gagal)'}</td><td class="num">${f(r.ii,1)}</td><td class="num">${r.im>0?f(r.im,1):'-'}</td><td class="num">${r.im>0?f(r.ei,2)+'%':'-'}</td></tr>`).join('')||'<tr><td colspan="7" class="empty">Belum ada data kalibrasi. Masukkan pembacaan multimeter lalu tekan Catat Kalibrasi.</td></tr>'}catch(e){}}
async function cal(){const m=$('mm').value,im=$('imm').value||0;if(!m){alert('Masukkan nilai tegangan multimeter terlebih dahulu');return}await J('/cal?mm='+m+'&imm='+im);loadCal()}
async function loadTest(){try{const d=await J('/testlog');
 $('tst').textContent=d.run?'Status: Sedang berjalan ('+d.el+' / 600 detik)...':(d.done?(d.pass?'Status: SELESAI \u2014 TERCAPAI (tanpa hang maupun putus Wi-Fi)':'Status: SELESAI \u2014 TIDAK TERCAPAI (terjadi putus Wi-Fi / sensor error)'):'Status: Belum dijalankan');
 $('pg').style.width=Math.min(100,Math.round(d.el/600*100))+'%';
 $('ttb').innerHTML=d.rows.map(r=>`<tr><td>${r.s} dtk</td><td class="num">${f(r.v,2)}</td><td class="num">${f(r.i,1)}</td><td class="num">${f(r.p,0)}</td><td class="num">${r.rssi===0?'AP':r.rssi+' dBm'}</td><td class="${r.wf?'ok':'er'}">${r.wf?'OK':'Putus'}</td></tr>`).join('')||'<tr><td colspan="6" class="empty">Belum ada log pengujian. Tekan Mulai Uji 10 Menit untuk memulai.</td></tr>'}catch(e){}}
async function tst(c){await J('/test?cmd='+c);loadTest()}
async function rs(w){await J('/reset?w='+w);loadSnaps();loadCal()}
loadSnaps();loadCal();loadTest();setInterval(loadTest,3000);loop();
</script></body></html>)rawliteral";

// ---------------------------- UTILITAS -------------------------------
static const char *rstText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "Power-on";
    case ESP_RST_SW:       return "Software";
    case ESP_RST_PANIC:    return "Panic";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "Watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default:               return "Lain";
  }
}

static int wifiState() {            // 0 = STA tersambung, 1 = mode AP, 2 = tidak ada
  if (WiFi.status() == WL_CONNECTED) return 0;
  return apMode ? 1 : 2;
}

static String ipText() {
  if (WiFi.status() == WL_CONNECTED) return WiFi.localIP().toString();
  if (apMode) return WiFi.softAPIP().toString();
  return String("-");
}

static void lcdPrint2(const char *l1, const char *l2) {
  if (!lcdOk) return;
  char a[24], b[24];
  snprintf(a, sizeof(a), "%-16.16s", l1);
  snprintf(b, sizeof(b), "%-16.16s", l2);
  lcd->setCursor(0, 0); lcd->print(a);
  lcd->setCursor(0, 1); lcd->print(b);
}

// Tampilan utama LCD: ditimpa di tempat (tanpa clear) agar tidak berkedip
static void lcdShow(bool ok, float v, float i, float p) {
  if (!ok) { lcdPrint2("INA219 ERROR", "Cek wiring I2C"); return; }
  char t1[24], t2[24];
  int ii = constrain((int)(i + 0.5f), 0, 999);
  int pp = constrain((int)(p + 0.5f), 0, 9999);
  static const char *ws[3] = {"WiFi", "AP", "NoWF"};
  snprintf(t1, sizeof(t1), "V:%.2fV I:%03dmA", v, ii);
  snprintf(t2, sizeof(t2), "P:%04dmW %s", pp, ws[wifiState()]);
  lcdPrint2(t1, t2);
}

static bool i2cPresent(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

// ---------------------------- TASK SAMPLING --------------------------
void samplerTask(void *) {
  const int W = 8;
  float vb[W] = {0}, ib[W] = {0};
  int idx = 0, cnt = 0;
  uint8_t fail = 0;
  uint32_t lastPub = millis(), lastRe = 0;
  bool inaOk = true;

  float sv = 0, si = 0, sp = 0; int sn = 0; uint32_t snapEnd = 0; bool snapAct = false;
  char curLabel[12] = "";

  float ti = 0; int tn = 0; uint32_t tareEnd = 0; bool tareAct = false;

  for (;;) {
    // ---- baca INA219 ----
    if (i2cPresent(INA_ADDR)) {
      if (!inaOk) { ina.begin(); INA_CAL(); }
      float bus = ina.getBusVoltage_V();
      float sh  = ina.getShuntVoltage_mV();
      float cur = ina.getCurrent_mA();
      fail = 0; inaOk = true;
      float vgen = bus + sh / 1000.0f;
      if (cur < 0) cur = 0;
      if (vgen < 0) vgen = 0;
      vb[idx] = vgen; ib[idx] = cur;
      idx = (idx + 1) % W; if (cnt < W) cnt++;
    } else {
      if (fail < 255) fail++;
      if (fail >= 3) {
        if (inaOk) { LOCK(); G.inaErr++; UNLOCK(); }
        inaOk = false;
        if (millis() - lastRe > 2000) { lastRe = millis(); ina.begin(); INA_CAL(); }
      }
    }

    // ---- publikasi tiap PUB_MS ----
    if (millis() - lastPub >= PUB_MS) {
      lastPub = millis();
      float v = 0, iraw = 0;
      for (int k = 0; k < cnt; k++) { v += vb[k]; iraw += ib[k]; }
      if (cnt) { v /= cnt; iraw /= cnt; }
      if (iraw < 0.3f) iraw = 0;

      bool ok = inaOk;
      int ws = wifiState();
      int rssi = (ws == 0) ? WiFi.RSSI() : 0;
      uint32_t drops = wifiDrops;
      bool saveOff = false;
      float newOff = 0;

      LOCK();
      // auto-tare arus standby Step-Up
      if (G.tareReq && !tareAct) {
        tareAct = true; G.tareBusy = true; G.tareReq = false;
        tareEnd = millis() + TARE_MS; ti = 0; tn = 0;
      }
      if (tareAct) {
        if (ok) { ti += iraw; tn++; }
        if (millis() >= tareEnd) {
          if (tn > 0) {
            G.iOffset = ti / tn;
            newOff = G.iOffset;
            saveOff = true;
          }
          tareAct = false; G.tareBusy = false;
        }
      }

      // hitung arus & daya aktual setelah dikurangi standby Step-Up
      float i = iraw - G.iOffset;
      if (i < I_DEADBAND_MA) i = 0;
      float p = v * i;

      G.seq++; G.ok = ok;
      G.v = ok ? v : 0;
      G.iraw = ok ? iraw : 0;
      G.i = ok ? i : 0;
      G.p = ok ? p : 0;
      if (ok) {
        if (v > G.vmax) G.vmax = v;
        if (i > G.imax) G.imax = i;
        if (p > G.pmax) G.pmax = p;
        G.mwh += p * (PUB_MS / 1000.0f) / 3600.0f;
      }

      // peringatan
      if (!ok)                        strlcpy(G.alert, "Sensor INA219 tidak terbaca (cek wiring I2C)", sizeof(G.alert));
      else if (v < 0.3f)              strlcpy(G.alert, "Generator belum menghasilkan tegangan", sizeof(G.alert));
      else if (v < VMIN_STEPUP)       snprintf(G.alert, sizeof(G.alert), "V_gen di bawah ambang Step-Up (%.1f V)", VMIN_STEPUP);
      else if (iraw > I_WARN_MA)      strlcpy(G.alert, "Arus sensor mendekati batas kalibrasi 1 A", sizeof(G.alert));
      else if (ws == 2)               strlcpy(G.alert, "Wi-Fi tidak tersambung", sizeof(G.alert));
      else                            G.alert[0] = 0;

      // titik uji (rata-rata SNAP_MS)
      if (G.snapReq && !snapAct) {
        snapAct = true; G.snapBusy = true; G.snapReq = false;
        snapEnd = millis() + SNAP_MS; sv = si = sp = 0; sn = 0;
        strlcpy(curLabel, G.snapLabel, sizeof(curLabel));
      }
      if (snapAct) {
        sv += G.v; si += G.i; sp += G.p; sn++;
        if (millis() >= snapEnd) {
          if (sn > 0 && G.nSnap < 12) {
            Snap &s = G.snaps[G.nSnap++];
            strlcpy(s.l, curLabel, sizeof(s.l));
            s.v = sv / sn; s.i = si / sn; s.p = sp / sn;
          }
          snapAct = false; G.snapBusy = false;
        }
      }

      // uji keandalan 10 menit, log tiap 2 menit
      if (G.tRun) {
        uint32_t el = (millis() - G.tT0) / 1000;
        G.tEl = el;
        if (el >= G.tNext && G.nRows < 8) {
          TRow &r = G.rows[G.nRows++];
          r.s = G.tNext; r.v = G.v; r.i = G.i; r.p = G.p; r.rssi = rssi; r.wf = (ws != 2);
          G.tNext += TEST_STEP;
          if (G.tNext > TEST_SEC) {
            G.tRun = false; G.tDone = true; G.tEl = TEST_SEC;
            G.tPass = (drops == dropsAtStart) && (G.inaErr == errAtStart);
          }
        }
      }
      uint32_t seq = G.seq;
      UNLOCK();

      if (saveOff) prefs.putFloat("ioff", newOff);

      lcdShow(ok, v, i, p);
      Serial.printf("%lu,%.3f,%.2f,%.1f (raw:%.2f)\n", (unsigned long)seq, v, i, p, iraw);
    }
    vTaskDelay(SAMPLE_MS / portTICK_PERIOD_MS);
  }
}

// ---------------------------- HANDLER WEB ----------------------------
static void sendJson(const String &s) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s);
}

void handleRoot() { server.send_P(200, "text/html; charset=utf-8", INDEX_HTML); }

void handleData() {
  State s; LOCK(); s = G; UNLOCK();
  String o; o.reserve(512);
  o += "{\"seq\":"; o += s.seq;
  o += ",\"v\":"; o += String(s.v, 3);
  o += ",\"i\":"; o += String(s.i, 2);
  o += ",\"iraw\":"; o += String(s.iraw, 2);
  o += ",\"ioff\":"; o += String(s.iOffset, 2);
  o += ",\"p\":"; o += String(s.p, 1);
  o += ",\"ok\":"; o += s.ok ? 1 : 0;
  o += ",\"vmax\":"; o += String(s.vmax, 3);
  o += ",\"imax\":"; o += String(s.imax, 2);
  o += ",\"pmax\":"; o += String(s.pmax, 1);
  o += ",\"mwh\":"; o += String(s.mwh, 3);
  o += ",\"up\":"; o += (uint32_t)(millis() / 1000);
  o += ",\"rssi\":"; o += (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
  o += ",\"drops\":"; o += (uint32_t)wifiDrops;
  o += ",\"sb\":"; o += s.snapBusy ? 1 : 0;
  o += ",\"tb\":"; o += s.tareBusy ? 1 : 0;
  o += ",\"rst\":\""; o += rstText();
  o += "\",\"ip\":\""; o += ipText();
  o += "\",\"alert\":\""; o += s.alert; o += "\"}";
  sendJson(o);
}

void handleOffset() {
  String mode = server.arg("mode");
  if (mode == "auto") {
    bool ok = false;
    LOCK();
    if (G.ok && !G.tareBusy && !G.tareReq) { G.tareReq = true; ok = true; }
    UNLOCK();
    sendJson(ok ? "{\"ok\":1}" : "{\"ok\":0}");
    return;
  }
  float val = server.arg("val").toFloat();
  if (val < 0) val = 0;
  LOCK();
  G.iOffset = val;
  UNLOCK();
  prefs.putFloat("ioff", val);
  sendJson("{\"ok\":1}");
}

static void cleanLabel(char *d, const String &src) {
  int n = 0;
  for (size_t k = 0; k < src.length() && n < 11; k++) {
    char c = src[k];
    d[n++] = (isalnum((unsigned char)c) || c == '-') ? c : '_';
  }
  d[n] = 0;
  if (n == 0) strlcpy(d, "titik", 12);
}

void handleSnap() {
  char lb[12]; cleanLabel(lb, server.arg("label"));
  bool ok = false;
  LOCK();
  if (!G.snapBusy && !G.snapReq && G.nSnap < 12) { strlcpy(G.snapLabel, lb, sizeof(G.snapLabel)); G.snapReq = true; ok = true; }
  UNLOCK();
  sendJson(ok ? "{\"ok\":1}" : "{\"ok\":0}");
}

void handleSnaps() {
  State s; LOCK(); s = G; UNLOCK();
  String o = "[";
  for (int k = 0; k < s.nSnap; k++) {
    if (k) o += ",";
    o += "{\"l\":\""; o += s.snaps[k].l; o += "\",\"v\":"; o += String(s.snaps[k].v, 3);
    o += ",\"i\":"; o += String(s.snaps[k].i, 2); o += ",\"p\":"; o += String(s.snaps[k].p, 1); o += "}";
  }
  o += "]"; sendJson(o);
}

void handleCal() {
  float mm = server.arg("mm").toFloat(), imm = server.arg("imm").toFloat();
  bool ok = false;
  if (mm > 0) {
    LOCK();
    if (G.nCal < 10) { G.cals[G.nCal++] = { G.v, mm, G.i, imm }; ok = true; }
    UNLOCK();
  }
  sendJson(ok ? "{\"ok\":1}" : "{\"ok\":0}");
}

void handleCals() {
  State s; LOCK(); s = G; UNLOCK();
  String o = "[";
  for (int k = 0; k < s.nCal; k++) {
    const Cal &c = s.cals[k];
    float e  = fabsf(c.vi - c.vm) / c.vm * 100.0f;
    float ei = (c.im > 0) ? fabsf(c.ii - c.im) / c.im * 100.0f : 0;
    if (k) o += ",";
    o += "{\"vi\":"; o += String(c.vi, 3); o += ",\"vm\":"; o += String(c.vm, 3);
    o += ",\"e\":"; o += String(e, 2); o += ",\"ii\":"; o += String(c.ii, 2);
    o += ",\"im\":"; o += String(c.im, 2); o += ",\"ei\":"; o += String(ei, 2); o += "}";
  }
  o += "]"; sendJson(o);
}

void handleTest() {
  String c = server.arg("cmd");
  LOCK();
  if (c == "start" && !G.tRun) {
    G.tRun = true; G.tDone = false; G.tPass = false; G.tT0 = millis();
    G.tEl = 0; G.tNext = 0; G.nRows = 0;
    dropsAtStart = wifiDrops; errAtStart = G.inaErr;
  } else if (c == "stop") {
    G.tRun = false;
  }
  UNLOCK();
  sendJson("{\"ok\":1}");
}

void handleTestLog() {
  State s; LOCK(); s = G; UNLOCK();
  String o = "{\"run\":"; o += s.tRun ? 1 : 0;
  o += ",\"done\":"; o += s.tDone ? 1 : 0;
  o += ",\"pass\":"; o += s.tPass ? 1 : 0;
  o += ",\"el\":"; o += s.tEl; o += ",\"rows\":[";
  for (int k = 0; k < s.nRows; k++) {
    const TRow &r = s.rows[k];
    if (k) o += ",";
    o += "{\"s\":"; o += r.s; o += ",\"v\":"; o += String(r.v, 3); o += ",\"i\":"; o += String(r.i, 2);
    o += ",\"p\":"; o += String(r.p, 1); o += ",\"rssi\":"; o += r.rssi; o += ",\"wf\":"; o += r.wf; o += "}";
  }
  o += "]}"; sendJson(o);
}

void handleReset() {
  String w = server.arg("w");
  LOCK();
  if (w == "stat") { G.vmax = G.imax = G.pmax = G.mwh = 0; }
  else if (w == "snap") { G.nSnap = 0; }
  else if (w == "cal") { G.nCal = 0; }
  UNLOCK();
  sendJson("{\"ok\":1}");
}

void handleCsv() {
  State s; LOCK(); s = G; UNLOCK();
  String o = "# TITIK UJI BUKAAN KATUP\nbukaan,V_V,I_aktual_mA,P_aktual_mW\n";
  for (int k = 0; k < s.nSnap; k++) { o += s.snaps[k].l; o += ","; o += String(s.snaps[k].v, 3); o += ","; o += String(s.snaps[k].i, 2); o += ","; o += String(s.snaps[k].p, 1); o += "\n"; }
  o += "\n# KALIBRASI INA219 vs MULTIMETER\nno,V_INA,V_multimeter,error_V_persen,I_INA_mA,I_multimeter_mA,error_I_persen\n";
  for (int k = 0; k < s.nCal; k++) {
    const Cal &c = s.cals[k];
    o += k + 1; o += ","; o += String(c.vi, 3); o += ","; o += String(c.vm, 3); o += ","; o += String(fabsf(c.vi - c.vm) / c.vm * 100.0f, 2);
    o += ","; o += String(c.ii, 2); o += ","; o += String(c.im, 2); o += ",";
    o += (c.im > 0) ? String(fabsf(c.ii - c.im) / c.im * 100.0f, 2) : String("-"); o += "\n";
  }
  o += "\n# UJI KEANDALAN 10 MENIT\ndetik,V_V,I_aktual_mA,P_aktual_mW,RSSI_dBm,WiFi\n";
  for (int k = 0; k < s.nRows; k++) {
    const TRow &r = s.rows[k];
    o += r.s; o += ","; o += String(r.v, 3); o += ","; o += String(r.i, 2); o += ","; o += String(r.p, 1);
    o += ","; o += r.rssi; o += ","; o += r.wf ? "OK" : "putus"; o += "\n";
  }
  o += "\n# RINGKASAN\nOffset_Standby_StepUp_mA,"; o += String(s.iOffset, 2);
  o += "\nV_maks_V,"; o += String(s.vmax, 3); o += "\nI_maks_mA,"; o += String(s.imax, 2);
  o += "\nP_puncak_mW,"; o += String(s.pmax, 1); o += "\nEnergi_mWh,"; o += String(s.mwh, 3);
  o += "\nWiFi_putus,"; o += (uint32_t)wifiDrops; o += "\n";
  server.sendHeader("Content-Disposition", "attachment; filename=plta_data.csv");
  server.send(200, "text/csv", o);
}

// ------------------------------ SETUP --------------------------------
void setup() {
  Serial.begin(115200);
  mtx = xSemaphoreCreateMutex();
  prefs.begin("plta", false);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(50);

  uint8_t la = 0;
  if (i2cPresent(0x27)) la = 0x27; else if (i2cPresent(0x3F)) la = 0x3F;
  if (la) {
    lcd = new LiquidCrystal_I2C(la, 16, 2);
    lcd->init(); lcd->backlight(); lcdOk = true;
  }
  Serial.printf("LCD: %s (0x%02X)\n", lcdOk ? "ditemukan" : "TIDAK ditemukan", la);
  lcdPrint2("PLTA Monitoring", "Memulai...");

  ina.begin();
  INA_CAL();
  Serial.printf("INA219 0x%02X: %s\n", INA_ADDR, i2cPresent(INA_ADDR) ? "OK" : "TIDAK ditemukan");

  // Wi-Fi (Mode AP Murni)
  WiFi.persistent(false);
  apMode = true;
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, AP_PASS);
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);

  String ip = ipText();
  Serial.println("Buka: http://" + ip);
  lcdPrint2("Mode AP (PLTA-*)", ip.c_str());
  delay(3000);

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/offset", handleOffset);
  server.on("/snap", handleSnap);
  server.on("/snaps", handleSnaps);
  server.on("/cal", handleCal);
  server.on("/cals", handleCals);
  server.on("/test", handleTest);
  server.on("/testlog", handleTestLog);
  server.on("/reset", handleReset);
  server.on("/csv", handleCsv);
  server.begin();

  memset(&G, 0, sizeof(G));
  G.iOffset = prefs.getFloat("ioff", 0.0f); // muat nilai offset standby tersimpan
  xTaskCreatePinnedToCore(samplerTask, "sampler", 8192, nullptr, 2, nullptr, 1);
}

// ------------------------------ LOOP ---------------------------------
void loop() {
  server.handleClient();
  delay(2);
}