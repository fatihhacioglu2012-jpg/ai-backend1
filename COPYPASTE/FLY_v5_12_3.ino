/*
 * ═══════════════════════════════════════════════════════════════════
 *  Deneyap Kart v2 — Quadcopter FC (FLIGHT)  [FLY V5.12.3]
 *
 *  V5.12.2 → V5.12.3 düzeltmesi (kullanıcı bildirimi: FPV'de web ARM HÂLÂ
 *  uygulanmıyordu — "mod DISARM'da kalıyor"):
 *   [K6] KESİN ÇÖZÜM — [K4]'teki dolaylı yol (pendingWebCmd kuyruğu + SBUS
 *        çerçevesine enjeksiyon + TTL) KALDIRILDI. Yerine: FPV'de web
 *        ARM/DISARM/KILL handleCmd içinde DOĞRUDAN applyRx'e verilir;
 *        paket seq = lastSeq+1 taşır → delta=+1 → replay koruması
 *        MATEMATİKSEL olarak asla reddetmez. Kuyruk/TTL/SBUS-çerçevesi
 *        bekleme yok. Ekseni/gazı güncel SBUS kanal değerleri taşır;
 *        ARM şartları (calibOk, killLatched, escReady, gaz boşta) aynen
 *        işler. EK GÜVENCE: her ARM reddinin sebebi armRejectReason'a
 *        yazılır ve web cevabında ("why") + /api/status'ta ("armwhy")
 *        görünür — sessiz red artık İMKÂNSIZ. FPV'de web DISARM kill
 *        latch'i de temizler (PANİK sonrası FPV içinde 'Kilidi Ac' yolu
 *        yoktu). KILL/PANİK ve failsafe DOKUNULMADI.
 *
 *  V5.12.1 → V5.12.2 düzeltmesi (kullanıcı talebi: FPV'de web ARM hâlâ
 *  uygulanmıyordu — ARM'ı engelleyen şart gevşetilecek):
 *   [K5] KESİN BULGU — [K4] ile replay reddi giderilmişti; geri kalan
 *        bloklayıcı applyRx ARM kapısındaki EĞİM şartıydı
 *        (ARM_MAX_TILT=12°): kart test/montaj konumu ~35° yatık olduğundan
 *        (telemetri R≈34.9°) "ARM: kart duz degil" reddi geliyordu.
 *        ÇÖZÜM: eğim şartı YALNIZ NORMAL modda zorunlu; FPV'de KALDIRILDI
 *        (kullanıcı talebi). FPV'de kalan şartlar: calibOk, killLatched
 *        (PANİK), escReady, gaz boşta (ARM_MAX_THR) — bunlar her modda
 *        zorunlu kalır (PANİK/failsafe güvenliği dokunulmaz). Normal mod
 *        davranışı DEĞŞMEDİ. DİKKAT: FPV ARM eğik zeminde verilirse
 *        açı-kontrolü "seviye" arar; pervanesiz test + gerçek uçuş
 *        duruşunda 'i'→'u' kalibrasyonu önerilir.
 *
 *  V5.12.0 → V5.12.1 düzeltmesi (kullanıcı hatası bildirimi: FPV'de web
 *  ARM uygulanmıyordu — kumanda gazı motorları döndürmüyordu):
 *   [K4] KESİN HATA — FPV modunda web ARM/DISARM/KILL applyRx'in SEQ
 *        REPLAY korumasına takılıyordu. Kök neden: FPV'de rcFeed her
 *        döngüde applyRx besler (rcSeq saniyede ~1000+ artar) ve
 *        lastSeq bu hızla büyür; web komutu ise BAĞIMSIZ webSeq sayacını
 *        kullanır. İki sayaç aynı sayı bölgesine düşünce web paketinin
 *        delta'sı [-1000,0] aralığına girer → applyRx paketi "replay"
 *        sanıp REDDER (V5.12.0'da [K1] ile eklenen web ARM yolu bu
 *        korumaya hiç hesap katmamıştı; [V1]'in FPV-içi kardeşi). ARM
 *        hiç uygulanmaz → armed=0 → kumanda gazı motorları döndürmez.
 *        PANİK/KILL aynı risk altındaydı (zamanlamaya göre reddedilebilir).
 *        ÇÖZÜM — tek seq sayacı ilkesi: web ARM/DISARM/KILL artık
 *        applyRx'e DOĞRUDAN gitmez; pendingWebCmd kuyruğuna yazılır
 *        (TTL 500 ms) ve rcFeed bir SONRAKİ SBUS çerçevesine cmd alanı
 *        olarak enjekte eder → paket rcSeq taşır (delta=+1 → asla
 *        reddedilmez), gaz/eks alanları GERÇEK SBUS değerleridir, ARM
 *        şartları (gaz boşta, kalibOk, tilt, escReady) aynen applyRx'te
 *        işler. SBUS ÖLÜYKEN gelen web DISARM/KILL: applyRx'e
 *        VERİLMEDEN (lastRxMs tazelenmesin → failsafe zamanlaması
 *        bozulmasın) doğrudan disarmNow/KILL-latch ile infaz edilir;
 *        SBUS ölüyken ARM kabul edilmez. handleCmd FPV ARM ön-kontrolü
 *        (SBUS canlı + gaz boşta → anında 400) korundu. FPV giriş/
 *        çıkışta kuyruk temizlenir. Normal modDavranışı: DEĞİŞMEDİ.
 *
 *  V5.11.2 → V5.12.0 (YENİ ÖZELLİK — kullanıcı talebi: FPV'de ARM/DISARM
 *  PC'den, kumanda yalnız kontrol; kumanda yolunda gyro testi zorunluluğu
 *  kaldırma):
 *   [K1] EKLEME — FPV modunda ARM/DISARM artık WEB'den (PC/telefon):
 *        /api/cmd CMD_ARM(3)/CMD_DISARM(4) FPV'de de kabul edilir (409
 *        istisna listesi: KILL + ARM + DISARM). FPV ARM güvenlik şartları
 *        (handleCmd içinde): SBUS linki CANLI (sbusRxOK) VE SBUS gaz
 *        boşta (rcThrottle(rcCh[3-1]) ≤ ARM_MAX_THR) — web paketinin
 *        gaz alanı değil GERÇEK kumanda gazı denetlenir. DISARM'da ek
 *        şart YOK (her zaman kabul — her an durdurma hakkı). Uçurtma
 *        yok: applyRx'teki kalibOk/killLatched/escReady/tilt şartları
 *        aynen geçerli. Web arayüzü: Uçuş sekmesi ARM/DISARM butonları
 *        FPV'de kilitten çıkarıldı + FPV sekmesine ARM/DISARM butonları
 *        eklendi (PC-KONSOL V1.3.0; FPV'de ön-koşul listesi ver=1'i
 *        istemez, gaz kontrolü SBUS CH3'ten yapılır).
 *   [K2] DEĞİŞİKLİK — CH5 ARM/DISARM kenarı KALDIRILDI (kumanda artık
 *        ARM/DISARM ÜRETMEZ; yalnız CH1-CH4 kontrol + CH6 KALKIŞ/İNİŞ
 *        kalır). rcSwitchCmd'de CH5 bloğu, prevCh5State ve RC_CH_ARM
 *        sabiti silindi; CH6 kenar algılama aynen korundu. DISARM
 *        güvenlik ağı: FPV'de DISARM web'den her an (K1).
 *   [K3] GÜVENLİK GEVŞETME (yalnız FPV yolu, kullanıcı talebi) — ARM için
 *        'g' (gyro scale doğrulama, 'x'+'y' eksen testleri) zorunluluğu
 *        FPV modunda KALDIRILDI: applyRx ARM kapısı 'gyroScaleVerified'
 *        şartını yalnız FPV DIŞINDA uygular; FPV'de calibOk yine ZORUNLU
 *        (ivme kalibrasyonu olmadan ARM yok) + log uyarısı basılır.
 *        NORMAL (web) modda 'g' zorunluluğu AYNEN KORUNDU. UYARI: gyro
 *        scale doğrulanmadan uçuş — scale hatalıysa dönme tepkileri
 *        orantısız olabilir; X testi temiz tekrarı yine tavsiye edilir.
 *   Failsafe, protokol, EEPROM (CALIB_VERSION=5), [L1] sınırlayıcı,
 *   [SB2]/[SB3]/[SB4]: DEĞİŞMEDİ.
 *
 *  V5.11.1 → V5.11.2 düzeltmesi (IMU montaj dönüşümü + mixer işareti +
 *  test eksen remap; iki bağımsız burun-yukarı ham IMU ölçümüyle kanıtlandı):
 *   [SB2] KESİN HATA (montaj kaynaklı) — kart yalnız ÇİP-AŞAĞI değil,
 *        EK OLARAK gövde etrafında 90° YAW yatık monte. İki bağımsız
 *        ölçümde (burun-yukarı ~33°, M1+M4/ön kenar yukarı) ham IMU:
 *        aX≈0 (−0.005..−0.03), aY≈−0.53, aZ≈−0.85. Bu, ham X'in YAN
 *        ekseni, ham Y'nin KUYRUK yönünü (burun = −ham Y), ham Z'nin
 *        AŞAĞIYI gösterdiğini kanıtlar; sensör sağ-el kuralıyla ham X =
 *        gövde SOL'u. Eski [V3] FLIP_X dönüşümü (ax, −ay, −az) bu
 *        montajda YANLIŞTI: burun-yukarıda P>0 yerine R değişiyordu
 *        (R=+33.75, P=0.85 — iki ölçümde aynı imza). Doğru dönüşüm T1
 *        (X↔Y swap + Z negate, det=+1, düzgün): gövde X=sensör Y,
 *        gövde Y=sensör X, gövde Z=−sensör Z. T1 ile: düz kartta R≈0,
 *        P≈0; burun-yukarı → P>0 (doküman beklentisi ARTIK tutar);
 *        sağa yatış → R>0. [V4] FLIP belirsizliği çözüldü →
 *        IMU_FLIP_AXIS_X kaldırıldı, ALT_flipY dosyası gereksizleşti.
 *        EEPROM kalibrasyonu (CALIB_VERSION=5) GEÇERLİ — 'k' gerekmez
 *        (işaret-simetrik kalibrasyon, kullanım noktasında dönüşüm).
 *   [SB3] KESİN HATA — MIX_ROLL +1 → −1. Eski +1 işareti T1 çerçevesinde
 *        roll döngüsünde POZİTİF geri besleme üretiyordu (uR>0 → sol
 *        motorlar azalır → sağ taraf yükselir → gx_t<0 → PID hatayı
 *        BÜYÜTÜR = kararsız). MIX_ROLL=−1 ile: p<0 → sol motorlar artar
 *        → sağa yatış → gx_t>0 → negatif geri besleme = stabil. Stick
 *        yönü doğal. (MIX_PITCH=+1 T1'de zaten stabil; MIX_YAW=−1 değil,
 *        yaw yöntemi tezgâhta DONANIMDA DOĞRULANMALI.)
 *   [SB4] GEREKLİ — verifyOneAxisImpl eksen remap: T1 ile gövde X gyro
 *        = sensör Y gyro olduğundan 'x' testi artık readFloatGyroY,
 *        'y' testi readFloatGyroX kullanır; [V3] negasyon bloğu
 *        KALDIRILDI (T1'de x/y işaret negasyonu yok, yalnız swap+Z).
 *        Yeni test tanımı: 'x' = roll (sol/sağ yatırma), 'y' = pitch
 *        (burun kaldırma/indirme).
 *   FPV/SBUS/protokol/EEPROM/akım sınırlayıcı: DEĞİŞMEDİ.
 *
 *  V5.11.0 → V5.11.1 düzeltmesi (SBUS giriş pedi taşıma — D2 → D3):
 *   [SB1] DEĞİŞİKLİK — RC_SBUS_PIN 43 (D2) → 44 (D3, UART0 RX pedi).
 *        Donanım tanısı: SBUS sinyali alıcı S pininde ~0.5V ölçüldü
 *        (sinyal üretiliyor ✓), ancak D2 pedinde kumanda açıkken SABİT
 *        3.3V ölçüldü (hat havada = veri GPIO43'a ulaşmıyor). Kablo
 *        değiştirilip yeniden test edildi → aynı sonuç. Alıcı besleme,
 *        binding ve port çıktısı sağlam olduğundan sorun kart tarafında
 *        değerlendirildi ve giriş D3 (GPIO44, UART0 RX pedi) pedine
 *        TAŞINDI. Seri1 konfigürasyonu DEĞİŞMEDİ: 100000 baud, 8E2,
 *        RX-invert (true). USB CDC aktif olduğundan UART0 pedleri
 *        serbesttir; GPIO44 invert'li SBUS RX için D2 ile aynı
 *        özelliktedir. Bağlantı: alıcı S → (isteğe bağlı 1k seri) →
 *        D3 pedi; alıcı − → GND, + → kart 5V. Diğer hiçbir modül
 *        etkilenmedi (applyRx/FPV/protokol/EEPROM aynen).
 *
 *  V5.10.1 → V5.10.2 düzeltmesi (çip-AŞAĞI montaj için IMU eksen dönüşümü;
 *  kart mekanik olarak çevrilemediği için düzeltme KOD tarafında yapıldı):
 *   [V3] KESİN HATA (montaj kaynaklı) — kart ÇİP-AŞAĞI monte edildiğinden
 *        sensör çerçevesi gövde çerçevesiyle Z ekseninde TERS. Bulgular:
 *        düz kartta aZ=-1g, R=±180°'de yapışma, 'y' testi "Isaret" FAIL
 *        (x PASS), CCW çevirişte gZ negatif. Çözüm: sensör okumaları
 *        gövde çerçevesine çevrilir (readImu normalize sonrası,
 *        computeAngles, verifyOneAxisImpl gyro işareti). Dönüşüm düzgün
 *        (det=+1): az ve gz MUTLAKA neglenir; FLIP_X seçiminde ay+gy,
 *        FLIP_Y seçiminde ax+gx ek olarak neglenir. Kalibrasyon
 *        (offAx..scaleAz, biasGx..) sensör-içsel ve işaret-simetrik
 *        olduğundan MEVCUT EEPROM kalibrasyonu GEÇERLİ kalır; 'k'
 *        yeniden GEREKMEZ (dönüşüm kullanım noktalarında uygulanır).
 *   [V4] DOĞRULANMALI — FLIP ekseni seçimi (IMU_FLIP_AXIS_X). İki olası
 *        sabit mevcut veriyle AYRIŞTIRILAMIYOR: 'g' testi her ikisinde de
 *        PASS eder; yanlış seçim Z etrafında 180° düzgün dönüşe eşittir
 *        (döngüler kararlı kalır AMA pitch/roll/yaw komut yönleri fiziksel
 *        TERS olur — tezgâhta yakalanır). Ayırt edici ölçüm: kartı BURUN-
 *        YUKARI kaldır + 'i' → ham aX işareti: NEGATİF → FLIP_AXIS_X=1
 *        (varsayılan dosya), POZİTİF → FLIP_AXIS_X=0 (ALT_flipY dosyası).
 *        Post-flash kontrol: düz kartta R≈0, P≈0; burun-yukarıda P>0.
 *
 *   [V5] KESİN HATA — IDE derlemesi: "'ScaleTestResult' does not name a
 *        type". [R1] yeniden: [V3] fonksiyonları ScaleTestResult'tan ÖNCE
 *        tanımlanmıştı; Arduino prototipleri ilk fonksiyondan önceye eklediği
 *        için prototipler struct'tan önce düştü. Düzeltme: struct tanımı
 *        [V3] bloğundan ÖNCEYE taşındı; davranış değişmedi (V5.10.3).
 *
 *  V5.10.3 → V5.11.0 (YENİ ÖZELLİK — kullanıcı talebi: batarya akım
 *  bütçesi sınırlayıcı; donanım: 2200 mAh 30C 3S LiPo, 2200 KV, 40 A ESC,
 *  5x4.5x3 pervane):
 *   [L1] EKLEME — Batarya sürekli akım tavanı = 2.2 Ah × 30 C = 66 A.
 *        Kartta akım sensörü YOK olduğundan akım GAZDAN MODELLE tahmin
 *        edilir: I_est = Σ MOTOR_I_FULL_A × x_i² (x_i = (m_i-1000)/1000).
 *        I_est > 66 A olursa TÜM motor sapmaları tek katsayıyla
 *        (ölçekli) kısılır → mixer geometrisi BOZULMAZ, yalnız toplam
 *        itki kısılır. control() içindeki tek çıkış noktasında çalıştığından
 *        FPV/SBUS dahil TÜM kontrol kaynaklarını kapsar. Sınır aktifken
 *        PID integratörleri dondurulur (limPrev; anti-windup → sınır
 *        kalkınca sıçrama olmaz). ARM (gaz ≤1030), failsafe (gaz→min)
 *        ve motor testi ('1'-'4', tezgâh) sınırlayıcının DIŞINDA.
 *        MOTOR_I_FULL_A=40 A TAHMİNİDİR — DONANIMDA DOĞRULANMALI
 *        (tezgâhta tek motor tam-gaz akımı ölçülüp sabit güncellenmeli).
 *        Telemetri değişmedi: TEL JSON ve PC-KONSOL V1.2.0 aynen;
 *        m= satırına yalnızca görsel 'Iest/lim' alanları eklendi.
 *
 *  V5.10.0 → V5.10.1 düzeltmesi (V5.10.0 TAM DENETİM turu; 10 adımlı
 *  protokol; tek mantık bulgusu yamalandı, diğer bulgular raporda):
 *   [V1] OLASI HATA — FPV ÇIKIŞINDA web komutları geçici olarak
 *        REDDEDİLEBİLİYORDU (PANİK dahil). Kök neden: applyRx'in tek
 *        paylaşılan lastSeq/seqSeen durumu RC oturumu ile web oturumu
 *        arasında köprüleniyor. FPV içinde RC seq döngü hızında büyür
 *        (~1000/sn); çıkışta web'in donmuş webSeq'i (≥10001) lastSeq'in
 *        1..1000 GERİSİNDE kalırsa applyRx'in replay koruması
 *        (delta ∈ [-1000,0] → return false) web isteklerini webSeq
 *        lastSeq'i geçene dek reddeder (~1000 istek ≈ 10-20 sn). Bu
 *        pencerede PANİK/KILL de sessizce {"ok":0} döner — "KILL her
 *        modda çalışır" taahhüdü zedelenir. DISARM şartı nedeniyle
 *        fiziksel risk yok (yede/inmiştir), ama emniyet yolu bozulmaz.
 *        Düzeltme (yalnız web katmanı; applyRx'e DOKUNULMADI):
 *        handleFpv çıkış dalında webSeq lastSeq'in güvenle önüne
 *        taşınır (lastSeq ∈ [1000,64000] → lastSeq+16; uç değerlerde
 *        10000 → büyük geri sıçrama = applyRx "yeni oturum" kabulü).
 *        FPV GİRİŞİ etkilenmez: rcSeq=1, webSeq ≥10001 → delta < -1000
 *        → applyRx zaten "yeni oturum" olarak kabul eder.
 *   [V2] KOZMETİK — loop içindeki [T1] açıklama bloğunun ilk satırının
 *        girintisi (3 boşluk → 2 boşluk); davranış DEĞİŞMEDİ.
 *
 *  V5.9.16 → V5.10.0 değişiklikleri (FPV MODU — kumanda kontrolü;
 *  KULLANICI ONAYLI kararlar: SBUS tek hat D2, CH5=ARM/DISARM,
 *  CH6=KALKIŞ/nötr/İNİŞ, mevcut hiçbir davranış değişmeden ekleme):
 *   [FP1] EKLEME — SBUS alıcı girişi. Microzone MC6REV2 (6 PWM + SBUS)
 *         alıcının SBUS çıkışı D2 (GPIO43) pinine 1k/2k gerilim bölücü
 *         üzerinden bağlanır; alıcı beslemesi kartın 5V pininden
 *         (alıcı aralığı 3.5-7.4 V; 3V3 kullanılmaz). Serial1: 100000
 *         baud, 8E2, RX invert (ESP32-S3 UART birimi donanımsal çevirir;
 *         ayrı inverter devresi gerekmez). Çerçeve: 25 bayt, 0x0F...0x00,
 *         16×11-bit kanal (172..1811), bayrak byte 23 (bit2=FAILSAFE,
 *         bit3=FRAME LOST). DONANIMDA DOĞRULANMALI.
 *   [FP2] EKLEME — FPV modu. fpvMode runtime bayrağı (EEPROM/NVS'e
 *         YAZILMAZ — kalibrasyon formatı dokunulmaz); /api/fpv?on=1|0 ile
 *         geçilir. ARM'lıyken geçiş REDDEDİLİR (409). Moda girişte SBUS
 *         kenar algılayıcıları sıfırlanır; İLK çerçeve komut üretmez
 *         (güç açılışı/mod geçişi kazara ARM/KALKIŞ koruması).
 *   [FP3] EKLEME — Kumanda → kontrol köprüsü. RC kanalları MEVCUT
 *         applyRx() üzerinden beslenir (ARM şartları, kill latch, seq,
 *         aralıklar aynen; applyRx'e DOKUNULMADI): CH1→roll, CH2→pitch,
 *         CH3→gaz (çubuk alt konumdaysa 1000'e sabit → ARM ≤1030 her
 *         zaman sağlanır), CH4→yaw, CH5 kenarı→ARM/DISARM, CH6
 *         kenarı→TAKEOFF/LAND. RC seq sayacı 1'den başlar (0 ASLA),
 *         killSequence=1 (KILL yalnız web PANİK'ten — değişmedi).
 *   [FP4] KORUMA — Failsafe DEĞİŞMEDİ. SBUS failsafe bayrağı gelince
 *         veya 500 ms çerçeve gelmeyince RC beslemesi DURUR → mevcut
 *         RC_TIMEOUT_MS + enterFailsafe() yolu kendi kendine tetiklenir.
 *         Kumanda kopması, web kopması ile AYNI emniyetten geçer.
 *   [FP5] GÜVENLİK — FPV modunda diğer kaynaklar kontrol ÜRETMEZ: web
 *         /api/cmd 409 döner, USB 'W' satırları reddedilir, ESP-NOW
 *         paketleri uygulanmaz. Tek kontrol kaynağı = SBUS (çelişkili
 *         hedef karışımı engellenir). Mod geçişi yalnız DISARM'da.
 *   [FP6] EKLEME — Web arayüzüne "FPV" sekmesi: yalnızca TELEMETRİ (RC
 *         link rozetleri, CH1..CH6 kanal barları, mod/ARM/hata/akis).
 *         Slider'lar bu sekmede YOKTUR; heartbeat FPV modunda durur.
 *         PC-KONSOL V1.2.0 (gömülü arayüz sürümü).
 *   [FP7] EKLEME — Seri 'r' komutu: CH1..CH8 ham değerleri + FAILSAFE/
 *         LOST bayrakları + frame sayacı (kablolama ve yön doğrulaması;
 *         DISARM'da da çalışır).
 *   [İ1][İ2][İ3] V5.9.16 denetim artıkları: V5.9.16 changelog bu başlığa
 *         eklendi (İ1); ilk satır "/*x" → "/*" (İ2); seq==0 girintisi
 *         düzeltildi (İ3).
 *
 *  V5.9.15 → V5.9.16 düzeltmesi (donanım kanıtlı KÖK NEDEN):
 *   [T1] KESİN HATA — ARM ile aynı döngü turunda sahte "FAILSAFE: radyo
 *        timeout". Kanıt: TESHIS satırı "4294967292 ms once" = 2^32-4 =
 *        -4 ms (işaretsiz taşma). handleCmd()/webCmdLine() applyRx(millis(),
 *        pkt) ile lastRxMs'i döngü başındaki now'dan İLERİDE yazabiliyordu;
 *        işaretsiz (now-lastRxMs) sardığında delta devasa pozitif görünüyordu.
 *        Düzeltme: radyo-timeout ve seq-resync karşılaştırmaları İMZALI
 *        long delta ile yapılır; TESHIS artık gerçek ms basar. Failsafe
 *        semantiği DEĞİŞMEDİ — negatif delta = taze bağlantı; yalnızca
 *        gerçek >500 ms gecikmede failsafe.
 *   (Bu başlık V5.9.16 teslimatında eksikti — [İ1] ile tamamlandı.)
 *
 *  V5.9.14 → V5.9.15 düzeltmeleri (RC timeout hâlâ tekrar ediyordu):
 *   [AP8] OLASI KÖK NEDEN + dayanıklılık — ARM'den sonra gaz kaydırıcısı
 *         sürüklendiğinde 'input' olayı HER piksel hareketinde bir HTTP
 *         isteği basıyordu (saniyede onlarca); ESP32 WebServer istekleri
 *         SIRALI işler — istek kuyruğu heartbeat'i 500 ms'den fazla
 *         geciktirebilir -> tazelik penceresi dolar -> FAILSAFE: radyo
 *         timeout. Çözüm (istemci): tüm komut gönderimleri sendCmd()
 *         üzerinden en fazla 20 istek/s'e kısıtlandı; heartbeat
 *         200->100 ms (gecikme toleransı ikiye katlandı). Çözüm
 *         (sunucu, teşhis): pencere dolduğunda kesinti sıra no + süre
 *         logu; radyo-timeout failsafe anında son geçerli komutun yaşı
 *         ve pencere durumu yazılıyor. Arayüzde 'akis' rozeti eklendi
 *         (/api/status'taki web alanı) — kullanıcı akışın canlı
 *         olup olmadığını görür. Failsafe semantiği DEĞİŞMEDİ:
 *         gerçek kopmada yine ~500-900 ms'de emniyete girer.
 *
 *  V5.9.13 → V5.9.14 düzeltmeleri (PC-KONSOL V1.1.0 hata raporları):
 *   [AP6] KESİN HATA — gömülü arayüz heartbeat'i `tel.kill`'e bakarak
 *         ks=6/1 gönderiyordu. "Kilidi Aç" (ks=0) sunucuda latch'i
 *         temizledikten sonra, ≤200 ms boyunca ESKİ tel.kill=1 değeriyle
 *         gelen heartbeat ks=6 yolluyor ve applyRx latch'i YENİDEN
 *         set ediyordu (belirti: PANİK→Kilidi Aç→ARM bir anlığına
 *         açılıp kapanıyordu). Heartbeat artık HER ZAMAN ks=1 gönderir
 *         (ks=1 latch'i ne açar ne kapatır — güvenli). KILL yalnız
 *         PANİK'ten (ks=6), unkill yalnız "Kilidi Aç"tan (ks=0).
 *         Slider (bindS) ve NÖTRLE düğmesindeki aynı tel.kill deseni
 *         de ks=1 yapıldı (aynı yarışın düşük olasılıklı kopyasıydı).
 *         Sunucu self-stream'deki killLatched?6:1 DOĞRU — değişmedi.
 *   [AP7] OLASI HATA + tasarım kusuru — istemci watchdog'u statü akışı
 *         2 sn gecikince heartbeat'i TAMAMEN durduruyordu (hbOn=false):
 *         300 ms tazelik penceresi doluyor → self-stream duruyor →
 *         500 ms'de FAILSAFE: radyo timeout. Yani her geçici WiFi/
 *         tarayıcı hıçkırığı garantili failsafe üretiyordu. Watchdog
 *         artık yalnız uyarır + nötrler, heartbeat SÜRER; gerçek
 *         kopmada istekler sunucaya ulaşmaz, pencere yine dolar,
 *         failsafe doğal çalışır. WEBCTL_MS 300→400 (hâlâ < 500 ms
 *         RC_TIMEOUT; 200 ms heartbeat + HTTP jitter payı). Armed
 *         iken pencere dolduğunda tek seferlik seri tanı logu.
 *
 *  V5.9.12 → V5.9.13 değişiklikleri (KABLOSUZ PC-KONSOL; KULLANICI ONAYLI:
 *  PC, drone'un kendi WiFi'sine bağlanacak; yer istasyonu kartı yok):
 *   [AP1] EKLEME — AP + WebServer. WIFI_STA → WIFI_AP_STA; softAP
 *        "FLY-KONSOL"/"12345678", kanal 1 (= RADIO_CH; ESP-NOW ile uyumlu),
 *        IP 192.168.4.1. Yollar: "/" (gömülü arayüz), "/api/status"
 *        (telemetri JSON), "/api/cmd" (komut). server.handleClient() loop'a
 *        girer; istemci yokken maliyeti ölçümlü kalır (kabul edilen risk).
 *   [AP2] EKLEME — Web kontrol yolu. Tüm web komutları MEVCUT applyRx()
 *        üzerinden uygulanır (ARM şartları, kill latch, seq, aralıklar
 *        aynen; applyRx'e dokunulmadı). Sunucu tarafı clamp: eksen
 *        [-1000,1000], gaz [1000,2000], ARM gazı ≤1030. Her /api/cmd
 *        çağrısı webCtlUntil (=now+300 ms) tazeliğini yeniler; loop,
 *        tazelik sürdikçe 20 ms'de bir web hedefleriyle MANUAL paketini
 *        applyRx'e besler (kendi kendine 50 Hz kontrol akışı).
 *        Tarayıcı koparsa akış 300 ms'de durur → 500 ms FAILSAFE
 *        (kopma emniyeti iki katmanlı korunur).
 *   [AP3] KISIT — İnteraktif/blokaj yapan kalibrasyon (g, k) WiFi üzerinden
 *        SUNULMAZ: bunlar Seri yolun interaktif akışına muhtaçtır ve
 *        loop'u saniyelerce bloklar. /api/cmd?c= yalnız s,t,i,u kabul eder;
 *        g/k için USB bağlantısı (IDE monitörü veya PC-KONSOL V1.0.0) gerekir.
 *        ARM için gereken 'g' her açılışta USB'den bir kez yapılır.
 *   [AP4] NOT — USB W yolu ile web yolu AYNI ANDA kullanılmamalıdır: seq
 *        kaynakları ayrıdır, karışırsa gereksiz "yeni oturum" mesajları
 *        üretilir (güvenlik etkisi yok, applyRx zaten korur).
 *   [AP5] EKLEME — Gömülü arayüz PC-KONSOL V1.1.0 (PROGMEM, tek dosya):
 *        Uçuş / Kurulum-SSS / Kart-Drone sekmeleri, ARM ön kontrol listesi,
 *        pervane onaylı motor testi, PANİK/KILL, kopma emniyeti. PC'de
 *        HTML dosyası GEREKMEZ; tarayıcı http://192.168.4.1 açar.
 *
 *  V5.9.11 → V5.9.12 değişiklikleri (USB/PC-KONSOL köprüsü; KULLANICI
 *  ONAYLI mimari karar: yer istasyonu kartı bozuldu, PC WebSerial
 *  üzerinden drone'un kendi kartına bağlanacak):
 *   [W1] EKLEME — Makine-okunur telemetri satırı. Loop içinde 100 ms
 *        arayla tek satır JSON ({"TEL":1,...}) seriye yazılır: R/P/Y,
 *        gx, m1..m4, thr, arm, mode, fault, bat (cV), alt, vel, seq,
 *        cal, ver, ovr. Amaç: PC-KONSOL HTML arayüzünün USB
 *        üzerinden tam telemetri alması. Mevcut insan-okur 250 ms
 *        satırı DEĞİŞMEDİ. ESP-NOW sendTel() DEĞİŞMEDİ. Yalnızca
 *        tanılama/haberleşme eklentisidir; kontrol/PID/mixer/arming
 *        koduna dokunulmaz.
 *   [W2] EKLEME — USB kontrol yolu. PC'den 'W' ile başlayan CSV satırı
 *        (W <cmd>,<roll>,<pitch>,<yaw>,<throttle>,<killSequence>,<seq>\n)
 *        handleSerial içinde toplanır, ControlPacket'e dönüştürülüp
 *        MEVCUT applyRx() fonksiyonuna beslenir. applyRx'in kendisi,
 *        ARM şartları, kill latch, seq mantığı, RC_TIMEOUT failsafe
 *        DEĞİŞTİRİLMEDİ — PC komutları ESP-NOW paketiyle birebir aynı
 *        kurallardan geçer (çift güvenlik doğal olarak korunur). Not:
 *        ESP-NOW callback'indeki CRC denetimi burada yoktur; USB hat
 *        güvenilirliği ve applyRx aralık denetimleri yeterlidir.
 *        'W' ön eki mevcut tek harf komutlarla çakışmaz. Gaz/eksen
 *        aralıkları applyRx'te zorunlu tutulur; geçersiz satır
 *        REDDEDİLİR ve bağlantı tazesini (lastRxMs) GÜNCELLEMEZ →
 *        bozuk veri dronu canlı tutamaz (500 ms sonra failsafe).
 *   [W3] Karar — groundMac (gerçek STATE MAC) adımı KULLANICI
 *        KARARIYLA İPTAL edildi. Placeholder MAC olduğu gibi kalır;
 *        ESP-NOW dinleme açılır ama yer istasyonu yokken zararsız
 *        (komut gelmez, ARM sağlanamaz). İleride kart alınırsa
 *        yeniden değerlendirilir.
 * ═══════════════════════════════════════════════════════════════════
 *
 *  V5.9.10 → V5.9.11 düzeltmeleri (canlı donanım doğrulamalı tur):
 *   [S1] KESİN HATA — 'g' gyro ölçek testinin hareketsizlik kapısı
 *        bu donanımda geçilemez durumdaydı. STABILITY_SPREAD_DEG=0.15
 *        iken kart kusursuz sabitken bile ölçülen açı salınımı
 *        0.20–0.35° idi (ivmeölçer gürültüsü + birleşik filtre
 *        salınımı; 3 bağımsız canlı ölçüm: 0.27/0.35, 0.20/0.30 ve
 *        taze kalibrasyon sonrası yine >0.15). Eşik 0.5° yapıldı:
 *        ölçülen gürültü tabanının ~1.5× üstü. Test geçerliliği
 *        korunur — asıl ölçüm 30–60° kasıtlı yatırma gerektirir,
 *        0.5°'lik titreşim bununla karışamaz.
 *   [S2] OLASI HATA — donanımda kanıtlandı. onlineGyroBias() kapısı
 *        DÜZELTİLMİŞ gyro değerlerini (gx+gy+gz) kullanıyordu; EEPROM
 *        bias'ı -12.6 dps bozuk olduğundan gx=+12.4 görünüyor ve
 *        kapı güncellemeyi sonsuza dek blokluyordu (kendi kendini
 *        kilitleyen döngü; 'c' ile taze kalibrasyon olmadan iyileşme
 *        imkânsızdı). Kapı artık bias'tan bağımsız bir hareketsizlik
 *        göstergesine bağlı: birleşik filtre açısının 500 ms
 *        aralıklarla 2.0°'den az değişmesi. Açı tahmini yerçekimine
 *        çapalandığı için bias hatasından etkilenmez; 2.0°/500ms
 *        (>4°/s dönüş) eşiği gerçek hareketi yakalar, duran kartta
 *        ölçülen ~0.3° gürültüye göre ~6× pay bırakır.
 *   [S3] Savunma katmanı. Açılışta EEPROM geçersizken hemen çalışan
 *        calibrateImu(), gyro ısınma geçişinde yanlış bias
 *        yakalayabilir (donanımda gözlenen bozuk bias'ın olası
 *        kökeni; eski sürüm kalıntısı da olabilirdi — ikisi de
 *        kapsanır). Kalibrasyondan önce 3 sn ısınma gecikmesi eklendi
 *        (LED mavi + seri mesaj). Kalıcı çözüm [S2] ile birlikte:
 *        açılışta yanlış bias yakalansa bile online düzeltme artık
 *        kendiliğinden iyileşebilir.
 *
 *  V5.9.9 → V5.9.10 düzeltmeleri (gerçek Arduino derleme turu):
 *   [R1] KESİN HATA — gerçek araç zincirinde kanıtlandı. Arduino IDE,
 *        .ino dosyası için otomatik fonksiyon prototipleri üretip
 *        İLK fonksiyon tanımından (crc16) önceye ekliyor. Eski
 *        konumda ScaleTestResult yapısının tanımı (satır 923) bu
 *        ekleme noktasından SONRA kaldığından hoist edilen
 *        "static ScaleTestResult verifyOneAxisImpl(char axis);"
 *        prototipi tipi görmeden derleniyor ve
 *        "'ScaleTestResult' does not name a type" hatası veriyordu
 *        (kullanıcının gerçek IDE derlemesi, hata satır 925).
 *        Düzeltme: ScaleTestResult tanımı ilk fonksiyon tanımından
 *        ÖNCEYE (FW_VERSION'dan hemen sonraya) taşındı. Yapı
 *        içeriği ve verifyOneAxisImpl gövdesi DEĞİŞMEDİ. Not:
 *        stub derlemesi (g++ -fsyntax-only) prototip hoisting
 *        yapmadığı için bu hatayı yakalayamadı; gerçek IDE
 *        derlemesi doğrulayıcıdır.
 *
 *  V5.9.8 → V5.9.9 düzeltmeleri (final denetim turu):
 *   [P1] diagUnitCheck: minimum geçerli örnek eşiği eklendi ([N1] ilkesi,
 *        N=100 → en az 75 geçerli). Yetersiz pencerede birim tespiti
 *        SONUÇ VERMEZ; az sayıda geçerli örnekle hesaplanan ortalama
 *        temsili olmadığından yanıltıcı birim çıkarımı engellenir.
 *   [P2] readImu: fiziksel aralık filtresi (B-4 savunma katmanı). LSM6DSM
 *        ivme FS en fazla ±16g, gyro FS en fazla ±2000dps'tir; bu
 *        sınırların üstündeki değer bu çipten GELEMEZ — kısa/bozuk I2C
 *        okumada başlatılmamış buffer çöpünün belirtisidir (B-4). Böyle
 *        örnekler bozuk-okuma tedarikine bağlanır (imuNanTotal,
 *        FAULT_IMU_READ). Gyro eşiği yalnız gyroScaleVerified iken
 *        uygulanır (doğrulanmamış LSB varsayımında yanlış pozitif olmasın).
 *        NOT: B-4 kütüphane denetimi (v1.0.2 kaynağı) hâlâ beklenmektedir;
 *        bu filtre tek başına yeterli savunma DEĞİLDİR.
 *   [P3] diagRawImu ('i'): çıktıya ARALIK-DIŞI kategorisi eklendi — B-4
 *        çöp okumalarının donanımda 'i' ile görünür olması için. OZET
 *        satırı artık 4 kategori basar (gecerli/I2C/NaN/aralik).
 *
 *  V5.9.7 → V5.9.8 düzeltmeleri (denetim bulguları B-2, B-3):
 *   [O1] diagRawImu 10-örneklik döngüsünde NaN/Inf örnekler artık
 *        geçerli sayılmaz: örnek başına işaret eklenir, geçerli/geçersiz
 *        ayrı sayılır ve döngü sonunda OZET satırı basılır
 *        (gecerli + I2C hatali + NaN/Inf). I2C sayacı mantığı ([J4])
 *        DEĞİŞMEDİ; her örnek nValid'e yalnızca bir kez kategorize edilir
 *        (çift sayım yok). |a| birim tespiti zaten [L2] ile I2C+NaN
 *        birlikte korunuyor; OZET, tüm örnekler geçersizse ham veriye
 *        güvenilmemesini açıkça bildirir.
 *   [O2] Tanılama mesajlarındaki hayali kaynak dosya adı, kurulu
 *        kütüphanenin gerçek dosya adıyla değiştirildi (2 mesaj:
 *        verifyGyroScaleBothAxes + diagUnitCheck).
 *
 *  V5.9.6 → V5.9.7 düzeltmeleri (denetim bulgusu B-1):
 *   [N1] calibrateImu() ve run6PosCalibration() kayıt aşamasına minimum
 *        geçerli örnek eşiği eklendi: geçerli örnek < N*3/4 ise kayıt
 *        reddedilir, mevcut güvenli tekrar mekanizması kullanılır. Eski
 *        kontrol (`nanBad2 >= N`) yalnızca "hiç geçerli örnek yok"
 *        durumunu yakalıyordu; tek geçerli örnekle bile kayıt kabul
 *        edilebiliyordu ve Welford::stddev() n<2 için 0.0f döndürdüğünden
 *        kalite kapıları (calibQ) koşulsuz geçiliyordu. Hareket/eğik
 *        ön-kontrol blokları DEĞİŞMEDİ; eşik yalnız kayıt aşamasındadır.
 *
 *  V5.9.2 → V5.9.3 düzeltmeleri:
 *   [G1] readImu() bool döndürür; başarısız okumada onlineGyroBias()
 *        çağrılmaz. onlineGyroBias() içine NaN/Inf kontrolü eklendi.
 *   [G2] onSent() artık asenkron gönderim sonucunu sayar (ackOk/ackFail,
 *        portMUX ile korumalı, 't' çıktısında gösterilir).
 *   [G3] IMU hata algılama davranışı netleştirildi: ardışık bozuk okuma
 *        (>50) ARM'lıyken FAULT_IMU_READ failsafe; HER bozuk okuma ayrıca
 *        kümülatif imuNanTotal sayacına yazılır ('t' çıktısı).
 *   [G4] verifyOneAxisImpl/computeAngles ham okuma NaN/Inf kontrolü;
 *        bozuk örnek integral ve ring güncellemesine katılmaz, test FAIL.
 *   [G5] USE_ENCRYPTED_ESPNOW: esp_now_set_pmk() esp_now_init()
 *        BAŞARISINDAN SONRAYA taşındı (IDF kaynağı: init öncesi
 *        ESP_ERR_ESPNOW_NOT_INIT döndürür — V5.9.2'de gizli hata).
 *
 *  V5.9.5 → V5.9.6 düzeltmeleri (NaN/Inf örnek filtreleme turu):
 *   [L1] calibrateImu + run6PosCalibration Welford blokları ve
 *        diagUnitCheck: NaN/Inf örnekler istatistiklere KATILMAZ (atlanır,
 *        sayılır); hareket-kontrol bloklarında NaN görülürse deneme/pozisyon
 *        tekrarı; tüm örnekler geçersizse kayıt reddedilir. Gerekçe:
 *        NaN, stddev/ortalama karşılaştırmalarını sessizce false yapar
 *        (örn. NaN > 0.15 → hareket tespiti atlanır), birim kapıları
 *        ancak sonda ve yalnızca ortalamaya NaN karışmışsa yakalar.
 *   [L2] diagRawImu: birim tespiti için kullanılan son okumalar I2C +
 *        NaN/Inf birlikte doğrulanır; geçersizse birim tespiti YAPILMAZ.
 *   - g0 seçimi ([J3]): yeniden doğrulandı — g0 ataması, "tüm eksenler
 *     aynı birimde" kontrolünden (allG || allMs2) SONRA çalışır;
 *     değişiklik gerekmedi.
 *
 *  Sürüm standardı güncellemesi (V5.9.5 Pro → FLY V5.9.5):
 *   - Yeni standart: FLY/STATE ön eki + MAJOR.MINOR.PATCH + sürüm sonu
 *     ibaresi. FLY = drone kartı kodu (bu dosya); STATE = yer istasyonu.
 *   - Kod içeriği DEĞİŞMEDİ; yalnızca sürüm etiketleri, FW_VERSION sabiti
 *     ve setup başlangıç mesajı yeni standarda uyarlandı.
 *   - Sürüm sonu ibaresi YOK: gerçek Arduino derlemesi henüz yapılmadı;
 *     ibare, derleme/geri bildirim sonuçlarına göre sonra eklenecek.
 *
 *  V5.9.4 → V5.9.5 düzeltmeleri (yalnızca kullanıcı maddeleri H1–H4;
 *  changelog'da [H1]–[H3] V5.9.4'te kullanıldığından [J1]–[J4] etiketlendi):
 *   [J1] readImu(): ofset/ölçek SONRASI ax,ay,az,rgx,rgy,rgz de isfinite
 *        ile doğrulanır; bozuksa aynı kötü-okuma tedarikine bağlanır
 *        (imuNanTotal++, ardışık sayaç, FAULT_IMU_READ, return false).
 *   [J2] onlineGyroBias(): gyro okumaları öncesi/sonrası nonSuccessCounter
 *        karşılaştırılır; I2C hatasında bias güncellemesi reddedilir.
 *   [J3] run6PosCalibration(): koşulsuz g0=1.0f hatası düzeltildi →
 *        g0 = allMs2 ? 9.81f : 1.0f (aWz hesabı az/g0 kullanır; g0 az
 *        birimiyle eşleşmezse m/s² kurulumlarda ZUPT/velZ/altEst bozulur).
 *   [J4] I2C hata kontrolü kalibrasyon/tanılama fonksiyonlarına eklendi:
 *        calibrateImu (2 blok), run6PosCalibration (2 blok/poz),
 *        computeAngles, verifyOneAxisImpl (gyro+ivme), diagRawImu (örnek
 *        başına işaret + |a| kontrolü), diagUnitCheck (hatalı örnek
 *        ortalamaya katılmaz). I2C hatalı örnekler geçerli sayılmaz.
 *
 *  V5.9.3 → V5.9.4 düzeltmeleri (derleme hatası giderimi):
 *   [H1] KESİN HATA — `lsm6dsm.h` diye dosya YOK (derleme: No such file).
 *        Kurulu kütüphane: Deneyap 6 Eksen Ataletsel Ölçüm Birimi v1.0.2.
 *        Gerçek başlık: Deneyap_6EksenAtaletselOlcumBirimi.h
 *        Gerçek sınıf:  LSM6DSM  (sınıf adı zaten doğruydu)
 *        Gerçek imza:   status_t begin(uint8_t address, ...) — adres ZORUNLU,
 *        başarı = IMU_SUCCESS (0). Eski `if (!imu.begin())` hem derlenmezdi
 *        hem polaritesi tersti. Artık 0x6A (kaynak: deneyapkart.org pin
 *        tanımları) denenir, olmazsa 0x6B (M02 modül varsayılanı).
 *   [H2] OLASI HATA — Kütüphane I2C hatasında NaN DEĞİL, başlatılmamış
 *        buffer çöpü döndürür (readRegisterInt16 myBuffer[2] başlatılmamış;
 *        GitHub v1.0.1 kaynağından kanıtlandı). NaN kontrolü bu durumu
 *        YAKALAYAMAZDI. readImu artık imu.nonSuccessCounter'ı (kütüphanenin
 *        kendi public hata sayacı) izleyerek I2C hatalı turları reddeder.
 *   [H3] İYİLEŞTİRME (talep edildi) — verifyOneAxisImpl: ring buffer dolmadan
 *        kararlılık doğrulaması yapılmaz (ringCount < RING iken snapshot alınmaz).
 *
 *  V5.9.1 → V5.9.2 düzeltmeleri:
 *   [F1] KH-1 — CMD_MOTOR_TEST motor no çözümü (throttle = 1000 + motor no)
 *   [F2] KH-2 — 'b'/'i'/'u' komutları ARM'lıyken reddediliyor (bloklama güvenliği)
 *   [F3] OH-1 — readImu NaN koruması + FAULT_IMU_READ failsafe
 *   [F4] OH-2 — esp_now_send dönüş değeri kontrolü + hata sayacı ('t' çıktısı)
 *   [F5] İY-2 — verifyOneAxisImpl içindeki global lastUs gölgelenmesi giderildi
 *   [F6] İY-4 — readBattery 100 ms'de bir güncelleniyor (döngü bütçesi)
 *
 *  Açık konular (bilinçli ertelendi):
 *   - imu.begin() dönüş semantiği: kullanılan lsm6dsm.h kütüphanesine bağlı,
 *     resmi Deneyap kütüphanesiyle uyumsuz — DOĞRULANMALI.
 *   - Pakete bootId/sessionId eklenmesi: protokol kararı (yer istasyonu ile).
 *
 *  V5.9 → V5.9.1 düzeltmeleri:
 *   [K1] H2 — seq büyük sıçrama (>1000) yeni oturum olarak algılanır
 *   [K2] clearCalibEEPROM armed durumunda reddedilir
 *   [K3] verifyOneAxisImpl — NaN/Inf ve sıfır süre koruması
 *   [K4] calibMode kaldırıldı (senkron akışta işlevsizdi)
 *   [K5] esp_wifi_set_channel + esp_now_set_pmk dönüşleri kontrol
 *   [K6] Gyro birim donanım doğrulama uyarısı netleştirildi
 *
 *  Test protokolu:
 *   'i' → Ham IMU (10 ornek)
 *   'u' → 2 sn ortalama + birim tespiti
 *   'g' → İki eksende gyro ölçek (ARM öncesi ZORUNLU)
 *   'k' → 6-poz ivme kalibrasyonu (opsiyonel)
 *   'b' → Batarya multimetre kalibrasyonu
 *   'c' → EEPROM + RAM temizle (DISARM gerekli)
 *   's' → Durum
 *   't' → Döngü istatistikleri
 *   'r' → RC kanal izleme (SBUS: CH1..CH8 + bayraklar) [FP7]
 *
 *  ⚠️  PERVANELER SÖKÜLÜ + MOTORLAR FİZİKSEL BAĞLANTISIZ OLMADAN TEST YAPMAYIN
 * ═══════════════════════════════════════════════════════════════════
 */

#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
// [H1] Gerçek kütüphane: Deneyap 6 Eksen Ataletsel Ölçüm Birimi v1.0.2
// (eski "lsm6dsm.h" dosyası mevcut değil — derleme hatasının kök nedeni)
#include "Deneyap_6EksenAtaletselOlcumBirimi.h"

extern void neopixelWrite(uint8_t pin, uint8_t r, uint8_t g, uint8_t b);

// ═════════════════ OPSİYONEL DONANIM ═════════════════
// #define USE_BAROMETER 1
#ifdef USE_BAROMETER
  #include <Adafruit_BME280.h>
  #define BARO_SDA D10
  #define BARO_SCL D11
  Adafruit_BME280 baro;
  static bool  baroOk = false;
  static float baroBase = 0;
  static bool  baroBaselineSet = false;
  static unsigned long lastBaroMs = 0;
  static bool  baroReadingValid = false;
  static const unsigned long BARO_STALE_MS = 200;
#endif

// #define USE_ENCRYPTED_ESPNOW 1
#ifdef USE_ENCRYPTED_ESPNOW
  static const uint8_t PMK[16] = {0x46,0x41,0x54,0x49,0x48,0x5F,0x50,0x4D,
                                   0x4B,0x5F,0x31,0x32,0x33,0x34,0x35,0x36};
  static const uint8_t LMK[16] = {0x46,0x41,0x54,0x49,0x48,0x5F,0x4C,0x4D,
                                   0x4B,0x5F,0x41,0x42,0x43,0x44,0x45,0x46};
#endif

// ═════════════════ PINLER ═════════════════
// [H1] Dahili IMU I2C adresi. Kaynak: deneyapkart.org pin tanımları kart
// üzerindeki IMU için 0x6A verir; M02 harici modül varsayılanı 0x6B.
// begin() ikisini sırayla dener → adres belirsizliği donanımda çözülür.
static const uint8_t IMU_ADDR_A = 0x6A;
static const uint8_t IMU_ADDR_B = 0x6B;

static const int PIN_M1 = D0, PIN_M2 = D1, PIN_M3 = D4, PIN_M4 = D5;

static const int   BAT_ADC_PIN   = -1;   // A0 bağlarsanız A0 yapın
static const float BAT_DIV_SCALE = 5.545f;
static const float BAT_ADC_VREF  = 3.30f;
static const float BAT_ADC_MAX   = 4095.0f;
static float       BAT_ADC_TRIM  = 1.000f;

// [FP1] SBUS alıcı girişi (Microzone MC6REV2 — 6 PWM + 1 SBUS).
// Bağlantı: alıcı VCC→kart 5V pini (alıcı 3.5-7.4 V), GND→GND,
// SBUS→(isteğe bağlı 1k seri)→D3. D0/D1/D4/D5 MOTOR pinleridir — DOKUNULMAZ.
// D3 = GPIO44 (kartın UART0 RX pedi; USB CDC kullanıldığından serbest).
// [SB1] V5.11.1: D2 (GPIO43) → D3 (GPIO44); D2 pedinde sinyal kartaya ulaşmadı.
static const uint8_t  RC_SBUS_PIN    = 44;    // D3
static const uint32_t RC_SBUS_BAUD   = 100000;
static const uint16_t RC_MIN_RAW     = 172;   // SBUS alt sınır
static const uint16_t RC_MAX_RAW     = 1811;  // SBUS üst sınır
static const uint16_t RC_THR_LOW     = 400;   // gaz çubuğu altında throttle=1000 (ARM ≤1030 güvencesi)
static const uint32_t RC_STALE_MS    = 500;   // çerçeve gelmezse besleme durur → mevcut RC_TIMEOUT devreye girer [FP4]
static const int      RC_CH_AUX      = 6;     // CH6: KALKIŞ(>1500)/nötr/İNİŞ(<1200) [FP3]; CH5 artık kullanılmıyor [K2]

// ═════════════════ PWM ═════════════════
static const uint32_t PWM_HZ = 50;
static const uint8_t  PWM_BITS = 14;
static const int MIN_US = 1000, MAX_US = 2000, HOVER_US = 1480, TEST_US = 1200;
static const uint32_t PWM_PERIOD_US = 1000000UL / PWM_HZ;
static const unsigned long ESC_ARM_HOLD_MS = 3000;
static const int MIX_ROLL = -1, MIX_PITCH = 1, MIX_YAW = 1;  // [SB3] roll: T1 cercevesinde negatif geri besleme icin -1

// ═════════════════ ESP-NOW ═════════════════
static uint8_t groundMac[6] = {0x24,0x6F,0x28,0xAA,0xBB,0xCC}; // ← DEĞİŞTİR!
static const uint8_t RADIO_CH = 1;
static const unsigned long RX_RATE_LIMIT_MS = 2;

// ═════════════════ ENUM ═════════════════
enum Cmd : uint8_t { CMD_MANUAL=0, CMD_TAKEOFF, CMD_LAND, CMD_ARM, CMD_DISARM, CMD_KILL, CMD_MOTOR_TEST };
enum Mode : uint8_t { MODE_DISARM=0, MODE_MANUAL, MODE_TAKEOFF, MODE_HOVER, MODE_LAND, MODE_FAILSAFE };
enum FaultCode : uint8_t {
  FAULT_NONE=0, FAULT_RADIO_TIMEOUT, FAULT_ATTITUDE, FAULT_RATE,
  FAULT_BATTERY_CRITICAL, FAULT_IMU_READ, FAULT_GYRO_STUCK,
  FAULT_ACCEL_STUCK, FAULT_LOOP_TIMEOUT, FAULT_KILL, FAULT_CALIB
};

// ═════════════════ PAKETLER ═════════════════
struct __attribute__((packed)) ControlPacket {
  uint8_t  cmd;
  int16_t  roll, pitch, yaw, throttle;
  uint8_t  killSequence;
  uint16_t seq;
  uint16_t crc;
};

struct __attribute__((packed)) TelemetryPacket {
  float    roll, pitch, yaw;
  int16_t  m1, m2, m3, m4;
  uint8_t  armed, mode, fault;
  int8_t   rssi;
  uint16_t battery_cV;
  uint32_t t_ms;
  float    alt_est_m, vel_z_mps;
  uint8_t  alt_valid;
  uint16_t seq_ack;
  uint16_t dt_max_us, dt_overruns;
  uint16_t crc;
};

// ═════════════════ KONTROL SABİTLERİ ═════════════════
static const float CF_ALPHA = 0.98f;
static const float GYRO_LPF = 0.18f;
static const float D_LIM    = 40.0f;
static const float Kp_ang = 2.4f, Kp_rate = 0.70f, Ki_rate = 0.010f, Kd_rate = 0.012f;
static const float Kp_yaw = 1.4f, Ki_yaw = 0.006f;
static const float MAX_ANGLE_CMD = 22.0f, MAX_RATE_CMD = 180.0f, MAX_YAW_RATE = 90.0f;
static const float PID_OUT_LIM = 350.0f, YAW_OUT_LIM = 250.0f;
static const unsigned long RC_TIMEOUT_MS = 500;
static const float FAIL_ANGLE = 55.0f, FAIL_ANGLE_NOW = 82.0f;
static const unsigned long FAIL_NOW_HOLD_MS = 80, FAIL_HOLD_MS = 250;
static const float FAIL_RATE = 400.0f;
static const float ARM_MAX_TILT = 12.0f;
static const int ARM_MAX_THR = MIN_US + 30;
static const unsigned long TAKEOFF_MS = 2800, LAND_MS = 3800;
static const int TAKEOFF_PEAK_US = 120, THROTTLE_SLEW = 6, FAIL_SLEW = 1;
static const float DT_MAX = 0.020f;
static const int STICK_DZ_RP = 30, STICK_DZ_Y = 30, STICK_DZ_THR = 80;
static const float VEL_DEADBAND = 0.15f, VEL_KP_US = 120.0f;
static const int VEL_CORR_LIM = 80;
static const uint32_t DT_WARN_US = 8000, DT_CRIT_US = 30000;
static const float ZUPT_ACCEL_THRESH = 0.15f;
static const float ZUPT_GYRO_THRESH  = 3.0f;
// [S1] V5.9.10'da 0.15 idi; canlı donanımda kart kusursuz sabitken ölçülen
// açı salınımı 0.20–0.35° (ivme gürültüsü + filtre) olduğundan kapı geçilemezdi.
// 0.5° = ölçülen gürültü tabanının ~1.5× üstü; 30–60° kasıtlı yatırma ile karışmaz.
static const float STABILITY_SPREAD_DEG = 0.5f;
static const unsigned long SEQ_RESYNC_MS = 500;
static const int32_t SEQ_JUMP_THRESHOLD = 1000;   // [K1] geri sıçrama eşiği

// ═════════════════ GYRO SCALE ADAYLARI ═════════════════
struct ScaleCandidate { float v; const char* n; };
static const ScaleCandidate SCALE_CANDIDATES[] = {
  {1.0f,               "DPS"},
  {57.2957795f,        "rad/s"},
  {4.375f / 1000.0f,   "LSB@125"},
  {8.75f  / 1000.0f,   "LSB@245"},
  {17.50f / 1000.0f,   "LSB@500"},
  {35.00f / 1000.0f,   "LSB@1000"},
  {70.00f / 1000.0f,   "LSB@2000"},
};
static const int N_SCALE_CANDS = sizeof(SCALE_CANDIDATES) / sizeof(SCALE_CANDIDATES[0]);
static const float SCALE_TOLERANCE = 0.05f;

// ═════════════════ GLOBAL DURUM ═════════════════
LSM6DSM imu;
static ControlPacket rxBuf[2];
static volatile uint8_t rxWrite=0; static volatile bool rxNew=false;
static volatile unsigned long lastRxMs=0; static volatile int8_t lastRssi=-100;
static portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;

static uint16_t lastSeq=0;
static bool seqSeen=false, killLatched=false;
static unsigned long lastSeqAt=0;
static const char *armRejectReason = "";  // [K6] son ARM red sebebi (web 'why' + /api/status 'armwhy')

static bool armed=false, failsafe=false, escReady=false, calibOk=false;
static uint8_t mode=MODE_DISARM;
static FaultCode lastFault=FAULT_NONE;
static unsigned long lastFailLog=0, lastRxAt=0;
static uint32_t espNowTxErr=0;
// [G2] asenkron gönderim sonucu sayaçları (onSent callback günceller)
// [G3] kümülatif bozuk IMU okuma sayacı (readImu günceller)
static portMUX_TYPE txStatMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t espNowAckOk=0, espNowAckFail=0;
static volatile uint32_t imuNanTotal=0;

// [FP2] FPV (kumanda) modu durumu — RUNTIME-only, EEPROM'a YAZILMAZ [FP2]
static bool      fpvMode      = false;  // true: kontrol kaynağı SBUS (tek kaynak [FP5])
static bool      sbusRxOK     = false;  // son çerçeve geçerli (FAILSAFE bayrağı yok) [FP4]
static bool      sbusFailsafe = false;  // alıcı FAILSAFE bayrağı (byte23 bit2)
static bool      sbusFrmLost  = false;  // alıcı FRAME LOST bayrağı (byte23 bit3)
static uint16_t  rcCh[16];              // ham SBUS kanal değerleri (172..1811)
static uint32_t  rcLastFrameMs = 0;     // son geçerli çerçeve zamanı
static uint32_t  rcFrameCount  = 0;     // link kalitesi göstergesi (~70/sn)
static uint16_t  rcSeq         = 1;     // RC paket seq sayacı (0 ASLA) [FP3]
// [K6] Web komut kuyrugu KALDIRILDI: FPV web ARM/DISARM/KILL handleCmd'den
// DOĞRUDAN applyRx'e gider (seq=lastSeq+1 → replay koruması asla reddetmez).
static uint8_t   sbusBuf[25];           // çerçeve tamponu
static uint8_t   sbusIdx       = 0;     // çerçeve içindeki konum
static int8_t    prevCh6State  = -1;    // kenar algılama: -1 bilinmiyor (ilk çerçeve komut üretmez [FP2]); 0 İNİŞ, 1 nötr, 2 KALKIŞ; CH5 kenarı [K2] ile kaldırıldı

static float roll=0, pitch=0, yaw=0;
static float gx=0, gy=0, gz=0, prevGx=0, prevGy=0, prevGz=0;
static float biasGx=0, biasGy=0, biasGz=0;
static float offAx=0, offAy=0, offAz=0;
static float scaleAx=1.0f, scaleAy=1.0f, scaleAz=1.0f;
static float g0=1.0f;
static float gyroScaleDps = 1.0f;
static bool  gyroScaleVerified = false;

static float iRoll=0, iPitch=0, iYaw=0;
static float tgtRoll=0, tgtPitch=0, tgtYawRate=0;
static int tgtThr=MIN_US, outThr=MIN_US;
static int m1=MIN_US, m2=MIN_US, m3=MIN_US, m4=MIN_US;

static unsigned long autoT0=0, badAttT0=0, badNowT0=0, lastUs=0, lastGoodControl=0;
static bool badAtt=false, badNow=false, skipControl=false;
static unsigned long motorTestUntil=0; static int motorTestId=0;

static float velZ=0, altEst=0, aWzFilt=0;
static float batV=0;
static bool batCalibrated=false, batteryOk=false;

struct LoopStats {
  uint32_t n=0; uint64_t sum_us=0;
  uint32_t min_us=0xFFFFFFFF, max_us=0;
  uint16_t overruns=0, warns=0;
} loopStats;

struct CalibQuality { float gyroStd=0, accStd=0; bool ok=false; } calibQ;

Preferences prefs;
static const uint8_t CALIB_VERSION = 5;

// Sürüm sabiti (standart md.4): başlık, setup mesajı ve raporla AYNI olmalı.
// [FP6] V5.10.0: FPV modu eklendi; gömülü arayüz PC-KONSOL V1.2.0.
// [K1-K3] V5.12.0: FPV'de ARM/DISARM web'den; CH5 kenarı kaldırıldı; FPV ARM'da gyro testi serbest.
// [V3] V5.10.2: çip-aşağı montaj için IMU eksen dönüşümü eklendi.
static const char FW_VERSION[] = "FLY V5.12.3";   // [K6] FPV web ARM/DISARM/KILL dogrudan applyRx (kuyruk yok, red sebebi raporlanir)

// [R1] Arduino IDE, otomatik ürettiği fonksiyon prototiplerini İLK
// fonksiyon tanımından önceye ekler. Fonksiyon imzasında kullanılan
// kullanıcı tanımlı tiplerin tanımı bu noktadan önce olmalıdır
// (aksi halde "does not name a type" derleme hatası oluşur).
struct ScaleTestResult { bool ok; float scale; const char* name; float err; const char* reason; };

// [V5] KESİN HATA (IDE derlemesiyle kanıtlandı): V5.10.2'de [V3] dönüşüm
// fonksiyonları bu struct'tan ÖNCE tanımlanmıştı → dosyanın ilk fonksiyonu
// artık crc16 değil imuMountTransformAccel oldu → Arduino üretilen
// prototipleri struct'tan ÖNCEYE ekledi → "'ScaleTestResult' does not name
// a type". Düzeltme: struct tanımı [V3] bloğundan ÖNCEYE taşındı (kod
// davranışı değişmedi; yalnızca tanım sırası).
// ═══════════════════ [SB2] IMU MONTAJ DÖNÜŞÜMÜ (çip-aşağı + 90° yaw) ═══════════════════
// Kart gövdeye ÇİP-AŞAĞI + gövde etrafında 90° YAW yatık monte (iki bağımsız
// burun-yukarı ölçümüyle kanıtlandı: ham aX≈0, ham aY≈-0.53, aZ≈-0.85 →
// ham X = gövde SOL'u, ham Y = KUYRUK, ham Z = AŞAĞI). Sensör çerçevesi
// gövde çerçevesine şu dönüşümle (T1) çevrilir (det=+1, YANİ DÜZGÜN —
// sağ-el oryantasyonu korunur, döngüler/pitch-roll-yaw kavramları bozulmaz):
//   gövde X = sensör Y, gövde Y = sensör X, gövde Z = -sensör Z.
// T1 ile beklenen imzalar: düz kart → R≈0, P≈0; burun-yukarı → P>0;
// sağa yatış → R>0; 'i' burun-yukarı → ham aY NEGATİF (ayırt edici).
// NOT: Dönüşüm KULLANIM noktalarında (normalize edilmiş değerler üzerinde)
// uygulanır; kalibrasyon sabitleri (offAx..scaleAz, biasGx..biasGz) ham
// sensör uzayında olduğundan ve işaret-simetrik hesaplandığından
// EEPROM kalibrasyonu GEÇERLİ kalır ('k' yeniden gerekmez).
#define IMU_MOUNT_Z_DOWN 1
static inline void imuMountTransformAccel(float &ax, float &ay, float &az) {
#if IMU_MOUNT_Z_DOWN
  float t = ax;
  ax = ay;    // gövde X = sensör Y
  ay = t;     // gövde Y = sensör X
  az = -az;   // gövde Z = -sensör Z (çip-aşağı)
#else
  (void)ax; (void)ay; (void)az;
#endif
}
static inline void imuMountTransformGyro(float &gx, float &gy, float &gz) {
#if IMU_MOUNT_Z_DOWN
  float t = gx;
  gx = gy;    // gövde X gyro = sensör Y gyro
  gy = t;     // gövde Y gyro = sensör X gyro
  gz = -gz;   // gövde Z gyro = -sensör Z gyro
#else
  (void)gx; (void)gy; (void)gz;
#endif
}

// ═════════════════ YARDIMCILAR ═════════════════
static uint16_t crc16(const uint8_t* d, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i=0;i<len;i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int j=0;j<8;j++) crc = (crc & 0x8000) ? (crc<<1)^0x1021 : (crc<<1);
  }
  return crc;
}

static uint32_t calibChecksum() {
  uint32_t h = 0x811C9DC5;
  auto mix = [&h](const void* p, size_t n) {
    const uint8_t* b = (const uint8_t*)p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
  };
  mix(&offAx,4); mix(&offAy,4); mix(&offAz,4);
  mix(&scaleAx,4); mix(&scaleAy,4); mix(&scaleAz,4);
  mix(&biasGx,4); mix(&biasGy,4); mix(&biasGz,4);
  mix(&gyroScaleDps,4);
  mix(&g0,4);
  uint8_t vflag = gyroScaleVerified ? 1 : 0;
  mix(&vflag, 1);
  mix(&BAT_ADC_TRIM, 4);
  return h;
}

static void ledSet(uint8_t r, uint8_t g, uint8_t b) {
#if defined(RGBLED)
  neopixelWrite(RGBLED, r, g, b);
#elif defined(RGB_BUILTIN)
  neopixelWrite(RGB_BUILTIN, r, g, b);
#endif
}

static void ledStatus(unsigned long now) {
  if (!calibOk) { ledSet(90,0,0); return; }
  if (!gyroScaleVerified) { ledSet(((now/250)&1)==0?90:20,20,0); return; }
  if (!escReady && mode!=MODE_FAILSAFE) { ledSet(0,0,40); return; }
  if (motorTestId) { ledSet(80,0,0); return; }
  if (failsafe || mode==MODE_FAILSAFE) { ledSet(((now/120)&1)==0?90:0,0,0); return; }
  if (!armed) { ledSet(0,18,0); return; }
  if (mode==MODE_TAKEOFF||mode==MODE_LAND) ledSet(40,20,0);
  else if (mode==MODE_HOVER) ledSet(0,40,10);
  else ledSet(40,28,0);
}

static void pwmAttach(int pin) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(pin, PWM_HZ, PWM_BITS);
#else
  static int ch=0; ledcSetup(ch, PWM_HZ, PWM_BITS); ledcAttachPin(pin, ch); ch++;
#endif
}

static void pwmWriteUs(int pin, int us) {
  if (us<MIN_US) us=MIN_US; if (us>MAX_US) us=MAX_US;
  const uint32_t maxDuty=(1UL<<PWM_BITS)-1;
  uint32_t duty=(uint32_t)us*maxDuty/PWM_PERIOD_US;
  if (duty>maxDuty) duty=maxDuty;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(pin, duty);
#else
  int ch=(pin==PIN_M1)?0:(pin==PIN_M2)?1:(pin==PIN_M3)?2:3;
  ledcWrite(ch, duty);
#endif
}

static void writeAllMotors(){ pwmWriteUs(PIN_M1,m1); pwmWriteUs(PIN_M2,m2); pwmWriteUs(PIN_M3,m3); pwmWriteUs(PIN_M4,m4); }
static void motorsMin(){ m1=m2=m3=m4=MIN_US; writeAllMotors(); }

static void escArmSequence() {
  Serial.printf("ESC arm: %lu ms @ %u Hz\n",(unsigned long)ESC_ARM_HOLD_MS,(unsigned)PWM_HZ);
  unsigned long t0=millis();
  while (millis()-t0<ESC_ARM_HOLD_MS){ motorsMin(); ledSet(0,0,30); delay(20); }
  escReady=true; Serial.println(F("ESC arm bitti."));
}

static int slewTo(int cur,int target,int step){
  if (cur<target) return min(cur+step,target);
  if (cur>target) return max(cur-step,target);
  return cur;
}

struct Welford {
  uint32_t n=0; double mean=0, m2=0;
  void reset(){ n=0; mean=0; m2=0; }
  void add(double x){
    n++;
    double d = x - mean;
    mean += d / n;
    m2 += d * (x - mean);
  }
  float stddev() const { return (n<2) ? 0.0f : sqrtf((float)(m2/n)); }
};

static bool gyroScaleMatchesCandidate(float v, float* matchedValue, const char** name) {
  if (!isfinite(v) || v <= 0) return false;
  int best = -1; float bestErr = 1e9f;
  for (int i = 0; i < N_SCALE_CANDS; i++) {
    float e = fabsf(v - SCALE_CANDIDATES[i].v) / SCALE_CANDIDATES[i].v;
    if (isfinite(e) && e < bestErr) { bestErr = e; best = i; }
  }
  if (best < 0 || bestErr > SCALE_TOLERANCE) return false;
  if (matchedValue) *matchedValue = SCALE_CANDIDATES[best].v;
  if (name) *name = SCALE_CANDIDATES[best].n;
  return true;
}

// ═════════════════ EEPROM ═════════════════
// [FP2] FPV durumu buraya YAZILMAZ — kalibrasyon formatı V5.9.11'den beri
// aynı (CALIB_VERSION=5); fpvMode yalnız RAM'de yaşar, açılışta false.
static void saveCalibToEEPROM() {
  uint32_t chk = calibChecksum();
  prefs.begin("calib", false);
  prefs.putUChar("ver", CALIB_VERSION);
  prefs.putFloat("offAx", offAx); prefs.putFloat("offAy", offAy); prefs.putFloat("offAz", offAz);
  prefs.putFloat("scAx", scaleAx); prefs.putFloat("scAy", scaleAy); prefs.putFloat("scAz", scaleAz);
  prefs.putFloat("bGx", biasGx); prefs.putFloat("bGy", biasGy); prefs.putFloat("bGz", biasGz);
  prefs.putFloat("gScale", gyroScaleDps);
  prefs.putFloat("g0", g0);
  prefs.putBool("gVerified", gyroScaleVerified);
  prefs.putFloat("trim", BAT_ADC_TRIM);
  prefs.putUInt("chk", chk);
  prefs.end();
  Serial.printf("EEPROM OK: g0=%.3f gScale=%.6f ver=%d chk=0x%08X\n",
                g0, gyroScaleDps, gyroScaleVerified, chk);
}

static bool loadCalibFromEEPROM() {
  prefs.begin("calib", true);
  uint8_t ver = prefs.getUChar("ver", 0);
  if (ver != CALIB_VERSION) {
    prefs.end();
    Serial.printf("EEPROM: surum %u (beklenen %u)\n", ver, CALIB_VERSION);
    return false;
  }

  float tOffAx = prefs.getFloat("offAx", NAN);
  float tOffAy = prefs.getFloat("offAy", NAN);
  float tOffAz = prefs.getFloat("offAz", NAN);
  float tScAx  = prefs.getFloat("scAx",  NAN);
  float tScAy  = prefs.getFloat("scAy",  NAN);
  float tScAz  = prefs.getFloat("scAz",  NAN);
  float tBGx   = prefs.getFloat("bGx",   NAN);
  float tBGy   = prefs.getFloat("bGy",   NAN);
  float tBGz   = prefs.getFloat("bGz",   NAN);
  float tGSc   = prefs.getFloat("gScale", NAN);
  float tG0    = prefs.getFloat("g0", 1.0f);
  bool  tVer   = prefs.getBool("gVerified", false);
  float tTrim  = prefs.getFloat("trim", 1.0f);
  uint32_t storedChk = prefs.getUInt("chk", 0);
  prefs.end();

  if (!isfinite(tOffAx) || !isfinite(tOffAy) || !isfinite(tOffAz)) {
    Serial.println(F("EEPROM: offset NaN")); return false;
  }
  if (!isfinite(tScAx) || !isfinite(tScAy) || !isfinite(tScAz)) {
    Serial.println(F("EEPROM: scale NaN")); return false;
  }
  if (!isfinite(tBGx) || !isfinite(tBGy) || !isfinite(tBGz)) {
    Serial.println(F("EEPROM: bias NaN")); return false;
  }

  auto scaleAxisOk = [](float v) {
    if (!isfinite(v) || v <= 0) return false;
    if (v >= 0.5f && v <= 2.0f)  return true;
    if (v >= 5.0f && v <= 11.0f) return true;
    return false;
  };
  if (!scaleAxisOk(tScAx)) { Serial.printf("EEPROM: scAx=%.3f\n", tScAx); return false; }
  if (!scaleAxisOk(tScAy)) { Serial.printf("EEPROM: scAy=%.3f\n", tScAy); return false; }
  if (!scaleAxisOk(tScAz)) { Serial.printf("EEPROM: scAz=%.3f\n", tScAz); return false; }

  if (fabsf(tBGx) > 100.0f || fabsf(tBGy) > 100.0f || fabsf(tBGz) > 100.0f) {
    Serial.println(F("EEPROM: bias absurt")); return false;
  }
  if (!isfinite(tGSc) || tGSc <= 0.0001f || tGSc > 200.0f) {
    Serial.printf("EEPROM: gScale=%.6f\n", tGSc); return false;
  }
  bool g0Ok = (isfinite(tG0) && ((tG0 > 0.85f && tG0 < 1.15f) || (tG0 > 9.0f && tG0 < 11.0f)));
  if (!g0Ok) {
    Serial.printf("EEPROM: g0=%.3f aralik disi\n", tG0); return false;
  }
  if (!isfinite(tTrim) || tTrim < 0.1f || tTrim > 10.0f) {
    Serial.println(F("EEPROM: trim gecersiz")); return false;
  }

  float bOffAx=offAx, bOffAy=offAy, bOffAz=offAz;
  float bScAx=scaleAx, bScAy=scaleAy, bScAz=scaleAz;
  float bBGx=biasGx, bBGy=biasGy, bBGz=biasGz;
  float bGSc=gyroScaleDps, bG0=g0;
  bool  bVer=gyroScaleVerified;
  float bTrim=BAT_ADC_TRIM;

  offAx=tOffAx; offAy=tOffAy; offAz=tOffAz;
  scaleAx=tScAx; scaleAy=tScAy; scaleAz=tScAz;
  biasGx=tBGx; biasGy=tBGy; biasGz=tBGz;
  gyroScaleDps=tGSc; g0=tG0;
  gyroScaleVerified=tVer;
  BAT_ADC_TRIM=tTrim;

  if (calibChecksum() != storedChk) {
    Serial.println(F("EEPROM: checksum uyusmuyor"));
    offAx=bOffAx; offAy=bOffAy; offAz=bOffAz;
    scaleAx=bScAx; scaleAy=bScAy; scaleAz=bScAz;
    biasGx=bBGx; biasGy=bBGy; biasGz=bBGz;
    gyroScaleDps=bGSc; g0=bG0;
    gyroScaleVerified=bVer; BAT_ADC_TRIM=bTrim;
    return false;
  }

  float matched=0; const char* mname="";
  if (!gyroScaleMatchesCandidate(tGSc, &matched, &mname)) {
    Serial.printf("EEPROM: gScale=%.6f adaya uymuyor → verified=false\n", tGSc);
    gyroScaleVerified = false;
  } else if (tVer) {
    Serial.printf("EEPROM: gScale=%s dogrulanmis, g0=%.2f\n", mname, g0);
  }

  calibOk = true;
  return true;
}

// [K2] armed kontrolü + RAM sıfırlama
static void clearCalibEEPROM() {
  if (armed) {
    Serial.println(F("HATA: ARM aktif — once DISARM"));
    return;
  }
  if (failsafe) {
    Serial.println(F("HATA: FAILSAFE aktif — once in, sonra sil"));
    return;
  }
  prefs.begin("calib", false); prefs.clear(); prefs.end();
  calibOk = false;
  gyroScaleVerified = false;
  gyroScaleDps = 1.0f;
  offAx = offAy = offAz = 0;
  scaleAx = scaleAy = scaleAz = 1.0f;
  biasGx = biasGy = biasGz = 0;
  g0 = 1.0f;
  BAT_ADC_TRIM = 1.0f;
  calibQ.ok = false;
  calibQ.gyroStd = 0;
  calibQ.accStd = 0;
  Serial.println(F("EEPROM + RAM temizlendi. ARM kilitli."));
  Serial.println(F("Kart yeniden baslatildiginda kalibrasyon gerekli."));
}

// ═════════════════ HIZLI KALİBRASYON ═════════════════
static bool calibrateImu() {
  const int N = 400;
  for (int attempt = 0; attempt < 4; attempt++) {
    ledSet(0, 0, 60);
    Serial.println(F("Kalibrasyon: karti duz ve sabit tut (2 sn)"));
    delay(300);

    Welford chkAx, chkAy, chkAz;
    unsigned long t0 = millis();
    // [J4] I2C hata kontrolü — hatalı örnekler geçerli kabul edilmez
    uint16_t nsc0 = imu.nonSuccessCounter;
    int nanBad = 0;   // [L1] NaN/Inf örnek sayacı
    while (millis()-t0 < 500) {
      float aX=imu.readFloatAccelX(), aY=imu.readFloatAccelY(), aZ=imu.readFloatAccelZ();
      // [L1] Geçersiz örnek istatistiklere KATILMAZ. Gerekçe: NaN, stddev
      // karşılaştırmasını sessizce false yapar (NaN > 0.15 → false) ve
      // hareket/egik tespiti atlanırdı; NaN'lı deneme aşağıda reddedilir.
      if (isfinite(aX) && isfinite(aY) && isfinite(aZ)) {
        chkAx.add(aX); chkAy.add(aY); chkAz.add(aZ);
      } else nanBad++;
      delay(10);
    }
    if (imu.nonSuccessCounter != nsc0) {
      Serial.println(F("I2C hatasi - ornekler gecersiz, tekrar"));
      ledSet(60,20,0); delay(400); continue;
    }
    if (nanBad > 0) {
      Serial.printf("NaN/Inf ornek (%d adet) - tekrar\n", nanBad);
      ledSet(60,20,0); delay(400); continue;
    }
    if (chkAx.stddev()>0.15f || chkAy.stddev()>0.15f || chkAz.stddev()>0.15f) {
      Serial.printf("Hareket (std %.2f %.2f %.2f)\n",
        chkAx.stddev(), chkAy.stddev(), chkAz.stddev());
      ledSet(60,20,0); delay(400); continue;
    }
    float horiz = sqrtf(chkAx.mean*chkAx.mean + chkAy.mean*chkAy.mean) /
                  sqrtf(chkAx.mean*chkAx.mean + chkAy.mean*chkAy.mean + chkAz.mean*chkAz.mean + 1e-6f);
    if (horiz > 0.10f) {
      Serial.printf("Kart egik (horiz=%.2f)\n", horiz);
      ledSet(60,20,0); delay(400); continue;
    }

    Welford wx, wy, wz, wgx, wgy, wgz;
    // [J4] I2C hata kontrolü — hatalı örnekler kayda geçmez
    uint16_t nsc1 = imu.nonSuccessCounter;
    int nanBad2 = 0;   // [L1] NaN/Inf örnek sayacı
    for (int i=0;i<N;i++) {
      float aX=imu.readFloatAccelX(), aY=imu.readFloatAccelY(), aZ=imu.readFloatAccelZ();
      float gX=imu.readFloatGyroX(),  gY=imu.readFloatGyroY(),  gZ=imu.readFloatGyroZ();
      // [L1] Geçersiz örnek ortalamalara/standart sapmalara KATILMAZ
      if (isfinite(aX) && isfinite(aY) && isfinite(aZ) &&
          isfinite(gX) && isfinite(gY) && isfinite(gZ)) {
        wx.add(aX); wy.add(aY); wz.add(aZ);
        wgx.add(gX); wgy.add(gY); wgz.add(gZ);
      } else nanBad2++;
      delay(3);
    }
    if (imu.nonSuccessCounter != nsc1) {
      Serial.println(F("I2C hatasi - ornekler gecersiz, tekrar"));
      ledSet(60,20,0); delay(400); continue;
    }
    // [N1] B-1 düzeltmesi: minimum geçerli örnek eşiği.
    // Eski kontrol `nanBad2 >= N` yalnızca "hiç geçerli örnek yok"
    // durumunu yakalıyordu; tek geçerli örnekle kayıt kabul edilir ve
    // stddev() n<2 için 0.0f döndürdüğünden calibQ kapıları koşulsuz
    // geçerdi. Yeni eşik: geçerli örnek < N*3/4 ise REDDET (eski
    // `nanBad2 >= N` durumu bu koşulun içinde kalır).
    // Gerekçe (rastgele yüzde değil): hareket/eğik ön-kontrolleri zaten
    // tamamen NaN'sız kontrol penceresi zorladığından kayıt aşamasındaki
    // kayıp yalnızca "ara sıra bozuk okuma" toleransı olabilir; %25'e
    // kadar kayıp ortalamayı ve birim kapısı (|a|, g~1 / m/s2~9.81)
    // kararını anlamlı ölçüde bozmaz, buna karşın %75'in altı stddev
    // tahmininin ve calibQ kapılarının güvenini taşıyamaz. Eşik ayrıca
    // n>=300 garanti ederek stddev() n<2 -> 0.0f üç durumunu imkansız
    // kılarken, sürekli/oturmuş bir bozuklukta tek-örnek-kurtarma
    // yerine mevcut güvenli tekrar mekanizmasını devreye alır.
    if (N - nanBad2 < (N * 3) / 4) {
      Serial.printf("HATA: yetersiz gecerli ornek (%d/%d) - tekrar\n",
                    N - nanBad2, N);
      ledSet(60,20,0); delay(400); continue;
    }
    if (nanBad2 > 0)
      Serial.printf("UYARI: %d ornek NaN/Inf — istatistiklere katilmadi (%d gecerli)\n",
                    nanBad2, N-nanBad2);

    float gMeas = sqrtf((float)wx.mean*(float)wx.mean
                      + (float)wy.mean*(float)wy.mean
                      + (float)wz.mean*(float)wz.mean);

    if (gMeas > 9.0f && gMeas < 11.0f) {
      Serial.printf(">>> BIRIM: m/s2 (|a|=%.2f)\n", gMeas);
    } else if (gMeas > 0.85f && gMeas < 1.15f) {
      Serial.printf(">>> BIRIM: g (|a|=%.2f)\n", gMeas);
    } else {
      Serial.printf("HATA: |a|=%.3f belirsiz (g~1 veya m/s2~9.81)\n", gMeas);
      Serial.println(F(">>> IMU/kutuphane sorunu — kalibrasyon reddedildi"));
      ledSet(60,20,0); delay(400); continue;
    }

    if (wz.mean <= 0) {
      Serial.printf("Kart TERS (Az=%.3f)\n", (float)wz.mean);
      ledSet(60,20,0); delay(400); continue;
    }

    biasGx = (float)wgx.mean; biasGy = (float)wgy.mean; biasGz = (float)wgz.mean;
    offAx = (float)wx.mean;
    offAy = (float)wy.mean;
    g0 = gMeas;
    offAz = (float)wz.mean - g0;
    scaleAx = scaleAy = scaleAz = 1.0f;

    calibQ.gyroStd = wgx.stddev() + wgy.stddev() + wgz.stddev();
    calibQ.accStd  = wx.stddev()  + wy.stddev()  + wz.stddev();
    calibQ.ok = (calibQ.gyroStd < 5.0f) && (calibQ.accStd < 0.5f);

    Serial.printf("g0=%.4f off=(%.3f %.3f %.3f) bias=(%.3f %.3f %.3f)\n",
                  g0, offAx, offAy, offAz, biasGx, biasGy, biasGz);

    calibOk = calibQ.ok;
    if (calibOk) {
      if (gyroScaleVerified) Serial.println(F(">>> Gyro dogrulama GECERSIZ: ivme kalib."));
      gyroScaleVerified = false;
      saveCalibToEEPROM();
    }
    return calibQ.ok;
  }
  calibOk = false;
  Serial.println(F("KALIBRASYON BASARISIZ"));
  return false;
}

// ═════════════════ 6-POZİSYON KALİBRASYON ═════════════════
struct AccelPos { const char* name; float dir[3]; };
static const AccelPos ACCEL_POS[6] = {
  {"DUZ (USB one)",   {0, 0,+1}},
  {"TERS (ustuustu)", {0, 0,-1}},
  {"BURUN YUKARI",    {0,+1, 0}},
  {"BURUN ASAGI",     {0,-1, 0}},
  {"SAG YATIK",       {+1,0, 0}},
  {"SOL YATIK",       {-1,0, 0}}
};

static bool run6PosCalibration() {
  if (armed) { Serial.println(F("Once DISARM")); return false; }
  const int N = 200;
  double sumMeas[6][3] = {0};

  Serial.println(F("\n=== 6-POZISYON IVME KALIBRASYONU ==="));
  for (int p=0;p<6;p++) {
    bool placed=false;
    while (!placed) {
      Serial.printf("[%d/6] %s - tusa bas ('q' iptal): ", p+1, ACCEL_POS[p].name);
      while (!Serial.available()) delay(50);
      char c = Serial.read();
      if (c=='q'||c=='Q') { Serial.println(F("Iptal")); return false; }
      while (Serial.available()) Serial.read();

      Welford cx, cy, cz;
      unsigned long t0=millis();
      // [J4] I2C hata kontrolü — hatalı örnekler geçerli kabul edilmez
      uint16_t nsc0 = imu.nonSuccessCounter;
      int nanBad = 0;   // [L1] NaN/Inf örnek sayacı
      while (millis()-t0<800) {
        float aX=imu.readFloatAccelX(), aY=imu.readFloatAccelY(), aZ=imu.readFloatAccelZ();
        // [L1] Geçersiz örnek istatistiklere KATILMAZ; NaN'lı pozisyon
        // aşağıda reddedilir (hareket tespiti NaN ile sessizce atlanırdı)
        if (isfinite(aX) && isfinite(aY) && isfinite(aZ)) {
          cx.add(aX); cy.add(aY); cz.add(aZ);
        } else nanBad++;
        delay(10);
      }
      if (imu.nonSuccessCounter != nsc0) {
        Serial.println(F("I2C hatasi - ornekler gecersiz, tekrar"));
        continue;
      }
      if (nanBad > 0) {
        Serial.printf("NaN/Inf ornek (%d adet) - tekrar\n", nanBad);
        continue;
      }
      if (cx.stddev()>0.15f||cy.stddev()>0.15f||cz.stddev()>0.15f) {
        Serial.println(F("Hareket - tekrar")); continue;
      }
      Welford sx, sy, sz;
      // [J4] I2C hata kontrolü — hatalı örnekler kayda geçmez
      uint16_t nsc1 = imu.nonSuccessCounter;
      int nanBad2 = 0;   // [L1] NaN/Inf örnek sayacı
      for (int i=0;i<N;i++) {
        float aX=imu.readFloatAccelX(), aY=imu.readFloatAccelY(), aZ=imu.readFloatAccelZ();
        // [L1] Geçersiz örnek ortalamalara KATILMAZ
        if (isfinite(aX) && isfinite(aY) && isfinite(aZ)) {
          sx.add(aX); sy.add(aY); sz.add(aZ);
        } else nanBad2++;
        delay(3);
      }
      if (imu.nonSuccessCounter != nsc1) {
        Serial.println(F("I2C hatasi - ornekler gecersiz, tekrar"));
        continue;
      }
      // [N1] B-1 düzeltmesi: minimum geçerli örnek eşiği (calibrateImu
      // ile aynı kural, N=200 -> geçerli >= 150; gerekçe orada).
      // sumMeas atamasına yetersiz veriyle asla ulaşılamaz.
      if (N - nanBad2 < (N * 3) / 4) {
        Serial.printf("HATA: yetersiz gecerli ornek (%d/%d) - tekrar\n",
                      N - nanBad2, N);
        continue;
      }
      if (nanBad2 > 0)
        Serial.printf("UYARI: %d ornek NaN/Inf — ortalamaya katilmadi (%d gecerli)\n",
                      nanBad2, N-nanBad2);
      sumMeas[p][0]=sx.mean; sumMeas[p][1]=sy.mean; sumMeas[p][2]=sz.mean;
      Serial.printf("Kayit: (%.3f %.3f %.3f)\n", sumMeas[p][0],sumMeas[p][1],sumMeas[p][2]);
      placed=true;
    }
  }

  // Cross-axis (birim duyarlı)
  Serial.println(F("\nCross-axis kontrol:"));
  for (int p=0;p<6;p++) {
    int target = -1;
    for (int ax=0; ax<3; ax++) if (ACCEL_POS[p].dir[ax] != 0) { target = ax; break; }
    if (target < 0) continue;
    float tv = fabsf(sumMeas[p][target]);
    float threshold = (tv > 5.0f) ? 1.5f : 0.15f;
    for (int ax=0; ax<3; ax++) {
      if (ax == target) continue;
      if (fabsf(sumMeas[p][ax]) > threshold) {
        Serial.printf("HATA: [%d] diger eksen %d = %.3f (>%.2f)\n",
                      p+1, ax, sumMeas[p][ax], threshold);
        return false;
      }
    }
  }

  // Offset + scale + eksenler arası birim tutarlılığı
  float nOff[3], nScale[3];
  bool isG[3] = {false,false,false};
  bool isMs2[3] = {false,false,false};

  for (int ax=0; ax<3; ax++) {
    int posIdx=-1, negIdx=-1;
    for (int p=0;p<6;p++) {
      if (ACCEL_POS[p].dir[ax]==+1) posIdx=p;
      if (ACCEL_POS[p].dir[ax]==-1) negIdx=p;
    }
    if (posIdx<0||negIdx<0) { Serial.println(F("Poz eksik")); return false; }
    float pos = sumMeas[posIdx][ax], neg = sumMeas[negIdx][ax];
    float bias = (pos+neg)/2.0f;
    float scale = (pos-neg)/2.0f;
    float absScale = fabsf(scale);

    if (scale <= 0) {
      Serial.printf("Eksen %d: NEGATIF scale=%.3f\n", ax, scale);
      return false;
    }
    isG[ax]   = (absScale > 0.85f && absScale < 1.15f);
    isMs2[ax] = (absScale > 9.0f && absScale < 11.0f);
    if (!isG[ax] && !isMs2[ax]) {
      Serial.printf("Eksen %d: scale=%.3f belirsiz birim\n", ax, scale);
      return false;
    }
    float biasLimit = isMs2[ax] ? 4.9f : 0.5f;
    if (fabsf(bias) > biasLimit) {
      Serial.printf("Eksen %d: bias=%.3f absurt\n", ax, bias);
      return false;
    }
    nOff[ax] = bias; nScale[ax] = scale;
  }

  bool allG   = isG[0]   && isG[1]   && isG[2];
  bool allMs2 = isMs2[0] && isMs2[1] && isMs2[2];
  if (!allG && !allMs2) {
    Serial.printf("HATA: eksenler farkli birimde (g=[%d,%d,%d] m/s2=[%d,%d,%d])\n",
                  isG[0], isG[1], isG[2], isMs2[0], isMs2[1], isMs2[2]);
    Serial.println(F(">>> Ayni kutuphane ayni birim dondurmeli"));
    return false;
  }

  offAx = nOff[0]; offAy = nOff[1]; offAz = nOff[2];
  scaleAx = nScale[0]; scaleAy = nScale[1]; scaleAz = nScale[2];
  // [J3] g0, ivme birimiyle TUTARLI olmalı. readImu()'daki dikey ivme
  // hesabı `aWz = ((az/g0)-1.0f)*...*9.81f` şeklindedir; az burada
  // (ham-ofset)/scale ile KÜTÜPHANE BİRİMİNDEDİR. az g ise g0=1.0f,
  // az m/s² ise g0=9.81f olmalı ki (az/g0) her zaman g cinsinden olsun.
  // Eski kod her durumda g0=1.0f atıyordu: m/s² biriminde durağan duruşta
  // az≈9.81 → (az/1 - 1)≈8.81 → aWz≈86 m/s² olurdu (sıfır olmalıyken);
  // ZUPT 'stationary' tespiti bozulur, hız/yükseklik entegrasyonu kaçardı.
  // (KESIN HATA, m/s² dönüşü olan kurulumlarda etkili.)
  g0 = allMs2 ? 9.81f : 1.0f;
  calibOk = true;
  if (gyroScaleVerified) Serial.println(F(">>> Gyro dogrulama GECERSIZ: 6-pos"));
  gyroScaleVerified = false;
  saveCalibToEEPROM();
  Serial.printf("Scales: (%.4f %.4f %.4f) birim: %s\n",
                scaleAx, scaleAy, scaleAz, allMs2 ? "m/s2" : "g");
  return true;
}

// ═════════════════ GYRO SCALE DOĞRULAMA ═════════════════
static float wrapAngleDelta(float a1, float a0) {
  float d = a1 - a0;
  while (d >  180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

static bool calibValuesValid() {
  if (!isfinite(offAx) || !isfinite(offAy) || !isfinite(offAz)) return false;
  if (!isfinite(scaleAx) || !isfinite(scaleAy) || !isfinite(scaleAz)) return false;
  if (scaleAx <= 0 || scaleAy <= 0 || scaleAz <= 0) return false;
  if (scaleAx > 11.0f || scaleAy > 11.0f || scaleAz > 11.0f) return false;
  return true;
}

// [G4] Ham ivme okuması NaN/Inf ise false döndürür (tek çağıran: verifyOneAxisImpl)
static bool computeAngles(float* angX, float* angY) {
  // [J4] I2C hata kontrolü: kütüphane hata anında NaN değil çöp döndürür;
  // nonSuccessCounter okuma öncesi/sonrası karşılaştırılır, hatalıysa açı
  // hesaplanmaz (çağıran tarafa angOk=false döner → örnek bozuk sayılır).
  uint16_t nsc0 = imu.nonSuccessCounter;
  float ax = (imu.readFloatAccelX() - offAx) / scaleAx;
  float ay = (imu.readFloatAccelY() - offAy) / scaleAy;
  float az = (imu.readFloatAccelZ() - offAz) / scaleAz;
  imuMountTransformAccel(ax, ay, az);   // [SB2] montaj dönüşümü (çip-aşağı + 90° yaw)
  if (imu.nonSuccessCounter != nsc0) return false;
  if (!isfinite(ax) || !isfinite(ay) || !isfinite(az)) return false;
  if (angX) *angX = atan2f(ay, az) * (180.0f/PI);
  if (angY) *angY = atan2f(-ax, sqrtf(ay*ay + az*az + 1e-6f)) * (180.0f/PI);
  return true;
}

static ScaleTestResult verifyOneAxisImpl(char axis) {
  ScaleTestResult r = {false, 0.0f, "", 0.0f, ""};
  if (armed) { r.reason = "ARM aktif"; return r; }
  if (axis != 'x' && axis != 'y') { r.reason = "Sadece X/Y"; return r; }
  if (!calibValuesValid()) { r.reason = "Kalib gecersiz"; return r; }

  Serial.println(F("\n=== GYRO SCALE TEST ==="));
  Serial.println(F("PERVANELER SOKULU, motorlar devre disi!"));
  Serial.print(F("Onay icin 'Y': "));
  while (true) {
    while (!Serial.available()) delay(50);
    char c = Serial.read();
    while (Serial.available()) Serial.read();
    if (c == 'Y' || c == 'y') break;
    if (c == 'q' || c == 'Q') { r.reason = "Iptal"; return r; }
  }

  Serial.printf("%c ekseninde test. DUZ SABIT.\n", axis);
  Serial.println(F("Adim 1: BASLANGIC tusa bas."));

  static const int RING = 100;
  float ringTarget[RING], ringOther[RING];
  for (int i = 0; i < RING; i++) { ringTarget[i] = 0; ringOther[i] = 0; }
  int ringIdx = 0, ringCount = 0;

  float integral = 0;
  bool nanSeen = false;   // [G4] bozuk (NaN/Inf) örnek bayrağı
  unsigned long scanLastUs = micros();
  unsigned long t0 = millis();
  struct Snapshot { float integral; float angleT; float angleO; unsigned long t; };
  Snapshot snap1 = {0,0,0,0}, snap2 = {0,0,0,0};
  bool have1 = false;

  while (millis() - t0 < 30000) {
    unsigned long now = micros();
    float dt = (now - scanLastUs) * 1e-6f;
    scanLastUs = now;
    // [G4] Bozuk örnek integral ve ring güncellemesine KATILMAZ
    // [J4] I2C hata kontrolü: gyro okuması (rate) ve ivme okuması
    // (computeAngles içi) öncesi/sonrası nonSuccessCounter karşılaştırılır;
    // I2C hatası da NaN/Inf gibi bozuk örnek sayılır.
    uint16_t nsc0 = imu.nonSuccessCounter;
    // [SB4] T1 dönüşümüyle gövde X gyro = sensör Y gyro, gövde Y gyro =
    // sensör X gyro → eksen remap: 'x' testi = ROLL (sol/sağ yatırma,
    // readFloatGyroY), 'y' testi = PITCH (burun kaldırma, readFloatGyroX).
    // T1'de x/y işaret negasyonu YOK (yalnız swap + Z negate).
    float rate = (axis=='x') ? imu.readFloatGyroY()-biasGy : imu.readFloatGyroX()-biasGx;
    float angX, angY;
    bool angOk = computeAngles(&angX, &angY);
    bool i2cErr = (imu.nonSuccessCounter != nsc0);
    float angTarget = 0.0f, angOther = 0.0f;   // [G4] bozuk örnekte güncellenmez
    if (i2cErr || !isfinite(rate) || !angOk) {
      nanSeen = true;
    } else {
      integral += rate * dt;
      angTarget = (axis=='x') ? angX : angY;
      angOther  = (axis=='x') ? angY : angX;
      ringTarget[ringIdx] = angTarget;
      ringOther[ringIdx]  = angOther;
      ringIdx = (ringIdx + 1) % RING;
      if (ringCount < RING) ringCount++;
    }

    if (Serial.available()) {
      char c = Serial.read();
      while (Serial.available()) Serial.read();
      if (c == 'q' || c == 'Q') { r.reason = "Iptal"; return r; }

      // [H3] Ring buffer dolmadan kararlılık doğrulaması YAPILMAZ:
      // az sayıda örnekle spread hesaplanrsa yanlış "sabit" kararı çıkabilir
      if (ringCount < RING) {
        Serial.printf("Ring doluyor (%d/%d) — bekleyin\n", ringCount, RING);
        continue;
      }

      float mnT=1e9f, mxT=-1e9f, mnO=1e9f, mxO=-1e9f;
      for (int i = 0; i < ringCount; i++) {
        if (ringTarget[i] < mnT) mnT = ringTarget[i];
        if (ringTarget[i] > mxT) mxT = ringTarget[i];
        if (ringOther[i]  < mnO) mnO = ringOther[i];
        if (ringOther[i]  > mxO) mxO = ringOther[i];
      }
      float spreadT = mxT - mnT;
      float spreadO = mxO - mnO;

      if (spreadT > STABILITY_SPREAD_DEG || spreadO > STABILITY_SPREAD_DEG) {
        Serial.printf("Sabit degil (%.2f/%.2f)\n", spreadT, spreadO);
        continue;
      }

      if (!have1) {
        snap1 = {integral, angTarget, angOther, millis()};
        have1 = true;
        Serial.printf("BASLA: ang=%.2f int=%.4f\n", angTarget, integral);
        Serial.printf("%s 30-60° yatir, DUR, tusa bas.\n", axis=='x'?"roll":"pitch");
      } else {
        snap2 = {integral, angTarget, angOther, millis()};
        Serial.printf("BIT: ang=%.2f int=%.4f\n", angTarget, integral);
        break;
      }
    }
    delay(2);
  }

  if (!have1 || snap2.t == 0) { r.reason = "Timeout"; return r; }
  // [G4] Test boyunca bozuk örnek görüldüyse doğrulama BAŞARISIZ
  if (nanSeen) { r.reason = "NaN ornek"; return r; }

  // [K3] Sıfır süre koruması
  if (snap2.t == snap1.t) { r.reason = "Sifir sure"; return r; }

  float deltaInt = snap2.integral - snap1.integral;
  float deltaAng = wrapAngleDelta(snap2.angleT, snap1.angleT);
  float deltaOther = wrapAngleDelta(snap2.angleO, snap1.angleO);
  Serial.printf("dInt=%+.4f dAngT=%+.2f dAngO=%+.2f\n", deltaInt, deltaAng, deltaOther);

  // [K3] NaN/Inf koruması
  if (!isfinite(deltaInt) || !isfinite(deltaAng) || !isfinite(deltaOther)) {
    r.reason = "Delta NaN/Inf"; return r;
  }

  if (fabsf(deltaOther) > 15.0f) { r.reason = "Cross-axis"; return r; }
  if (fabsf(deltaAng) < 20.0f) { r.reason = "Yatis<20"; return r; }
  if (fabsf(deltaAng) > 90.0f) { r.reason = "Yatis>90"; return r; }
  if (fabsf(deltaInt) < 1e-4f) { r.reason = "Gyro sifir"; return r; }
  if ((deltaAng > 0) != (deltaInt > 0)) { r.reason = "Isaret"; return r; }

  float measured = fabsf(deltaAng) / fabsf(deltaInt);
  // [K3] measured NaN koruması
  if (!isfinite(measured)) { r.reason = "Measured NaN"; return r; }

  int best = -1; float bestErr = 1e9f;
  for (int i = 0; i < N_SCALE_CANDS; i++) {
    float e = fabsf(measured - SCALE_CANDIDATES[i].v) / SCALE_CANDIDATES[i].v;
    if (isfinite(e) && e < bestErr) { bestErr = e; best = i; }
  }
  // [K3] best<0 koruması — dizi erişiminden önce
  if (best < 0) { r.reason = "Aday bulunamadi (NaN)"; return r; }

  Serial.printf("Scale=%.6f en yakin %s fark %.2f%%\n",
                measured, SCALE_CANDIDATES[best].n, bestErr*100);

  if (bestErr > SCALE_TOLERANCE) {
    Serial.println(F("HATA: adaya uymuyor"));
    for (int i = 0; i < N_SCALE_CANDS; i++) {
      float e = fabsf(measured - SCALE_CANDIDATES[i].v) / SCALE_CANDIDATES[i].v;
      Serial.printf("  %-12s %.6f fark %.2f%%\n",
                    SCALE_CANDIDATES[i].n, SCALE_CANDIDATES[i].v, e*100);
    }
    r.reason = "Adaya uymuyor"; return r;
  }
  r.ok = true;
  r.scale = SCALE_CANDIDATES[best].v;
  r.name = SCALE_CANDIDATES[best].n;
  r.err = bestErr;
  return r;
}

static bool verifyGyroScaleBothAxes() {
  Serial.println(F("\n=== GYRO SCALE IKI EKSEN ==="));
  ScaleTestResult rx = verifyOneAxisImpl('x');
  if (!rx.ok) { Serial.printf("X FAIL: %s\n", rx.reason); gyroScaleVerified = false; return false; }
  Serial.printf("X PASS: %s (%.2f%%)\n", rx.name, rx.err*100);

  ScaleTestResult ry = verifyOneAxisImpl('y');
  if (!ry.ok) { Serial.printf("Y FAIL: %s\n", ry.reason); gyroScaleVerified = false; return false; }
  Serial.printf("Y PASS: %s (%.2f%%)\n", ry.name, ry.err*100);

  float diff = fabsf(rx.scale - ry.scale) / rx.scale;
  if (diff > 0.03f) { Serial.printf("TUTARSIZ %.1f%%\n", diff*100); gyroScaleVerified = false; return false; }

  gyroScaleDps = (rx.scale + ry.scale) / 2.0f;
  gyroScaleVerified = true;
  Serial.printf(">>> PASS: %.6f\n", gyroScaleDps);
  // [K6] Donanım/kaynak doğrulama uyarısı
  Serial.println(F(">>> UYARI: Kutuphane birimi DONANIM/KAYNAK dogrulamasi gerekli"));
  Serial.println(F(">>> 'i' ve 'u' cikti + Deneyap_6EksenAtaletselOlcumBirimi.cpp kaynagi ile kesinlesir"));
  saveCalibToEEPROM();
  return true;
}

// ═════════════════ TANI: HAM IMU ═════════════════
static void diagRawImu() {
  if (armed) { Serial.println(F("RED: ARM aktif — once DISARM")); return; }
  Serial.println(F("\n=== HAM IMU (kutuphane cikisi) ==="));
  Serial.println(F("10 ornek, 100ms arayla. Drone SABIT."));
  int i2cBad = 0;   // [J4] I2C hatalı örnek sayacı
  int nanBad = 0;   // [O1] B-2: NaN/Inf örnek sayacı
  int rngBad = 0;   // [P3] aralık dışı (fiziksel olarak imkânsız) örnek sayacı
  int nValid = 0;   // [O1] B-2: tamamen geçerli örnek sayacı
  // [P3] Fiziksel sınırlar ([P2] ile aynı ilke): ivme FS ≤ ±16g, gyro FS
  // ≤ ±2000dps. aLim kütüphane ivme birimindedir (g0 ile ölçekli); gyro ham
  // değeri yalnız doğrulanmış ölçekle dps'e çevrilebilir — doğrulanmamışsa
  // gyro aralığı kontrol edilmez (yanlış pozitif olmasın).
  const float aLimR = 16.0f * g0;
  const float gLimR = gyroScaleVerified ? (2001.0f / gyroScaleDps) : 1e9f;
  for (int i = 0; i < 10; i++) {
    // [J4] Her örnek için okuma öncesi/sonrası nonSuccessCounter kontrolü
    uint16_t nsc0 = imu.nonSuccessCounter;
    float aX=imu.readFloatAccelX(), aY=imu.readFloatAccelY(), aZ=imu.readFloatAccelZ();
    float gX=imu.readFloatGyroX(),  gY=imu.readFloatGyroY(),  gZ=imu.readFloatGyroZ();
    bool err = (imu.nonSuccessCounter != nsc0);
    // [O1] B-2: NaN/Inf örnek geçerli ölçüm DEĞİLDİR; ayrı işaretlenir
    bool nan = !isfinite(aX) || !isfinite(aY) || !isfinite(aZ) ||
               !isfinite(gX) || !isfinite(gY) || !isfinite(gZ);
    // [P3] NaN ile karşılaştırma false döndürdüğü için rng ve nan ayrık kalır
    bool rng = fabsf(aX) > aLimR || fabsf(aY) > aLimR || fabsf(aZ) > aLimR ||
               fabsf(gX) > gLimR || fabsf(gY) > gLimR || fabsf(gZ) > gLimR;
    if (err) i2cBad++;
    if (nan) nanBad++;
    if (rng) rngBad++;
    if (!err && !nan && !rng) nValid++;   // çift sayım yok: geçerli = üç kontrol de temiz
    Serial.printf("[%d]%s aX=%9.4f aY=%9.4f aZ=%9.4f | gX=%9.4f gY=%9.4f gZ=%9.4f\n",
                  i, err ? " *I2C HATA — ornek gecersiz*"
                         : (nan ? " *NaN/Inf — ornek gecersiz*"
                                : (rng ? " *ARALIK DISI — ornek supheli (B-4?)*" : "")),
                  aX, aY, aZ, gX, gY, gZ);
    delay(100);
  }
  if (i2cBad > 0)
    Serial.printf("UYARI: %d ornekte I2C hatasi — o örnekler GECERSIZ\n", i2cBad);
  // [O1] B-2: geçerli/geçersiz ayrımı özeti. Her örnek nValid'e en fazla
  // bir kez girer; I2C+NaN çakışmasında örnek iki sayacında da görünür
  // (sayılar kendi tanımlarıyla doğru) ama nValid'e girmesin.
  Serial.printf("OZET: %d gecerli, %d I2C hatali, %d NaN/Inf, %d aralik-disi (10 ornek)\n",
                nValid, i2cBad, nanBad, rngBad);
  if (nValid == 0)
    Serial.println(F("UYARI: gecerli ornek YOK — ham veri güvenilmez, birim tespiti de yapılamaz"));
  if (rngBad > 0)
    Serial.println(F("UYARI: aralik-disi ornek VAR — LSM6DSM FS sınırı aşıldı, kütüphane çöpü (B-4) şüphesi"));
  uint16_t nscE = imu.nonSuccessCounter;
  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();
  bool errE = (imu.nonSuccessCounter != nscE);
  // [L2] Birim tespiti öncesi okumalar I2C + NaN/Inf birlikte doğrulanır
  bool badE = errE || !isfinite(ax) || !isfinite(ay) || !isfinite(az);
  float mag = sqrtf(ax*ax + ay*ay + az*az);
  Serial.printf("\n|a| = %.4f%s\n", mag, badE ? "  (GECERSIZ — I2C hatasi veya NaN/Inf)" : "");
  if (badE)                              Serial.println(F(">>> Accel: gecersiz okuma — birim tespiti YAPILAMAZ"));
  else if (mag > 9.0f && mag < 11.0f)    Serial.println(F(">>> Accel: m/s2"));
  else if (mag > 0.85f && mag < 1.15f)   Serial.println(F(">>> Accel: g"));
  else if (mag > 100.0f)                  Serial.println(F(">>> Accel: HAM LSB"));
  else                                    Serial.println(F(">>> Accel: BELIRSIZ"));
  Serial.println(F(">>> 'g' komutu gyro birimi için ZORUNLU"));
}

// ═════════════════ TANI: BİRİM ═════════════════
static void diagUnitCheck() {
  if (armed) { Serial.println(F("RED: ARM aktif — once DISARM")); return; }
  Serial.println(F("\n=== BIRIM TESPITI (2 sn ortalama) ==="));
  Serial.println(F("Drone SABIT tutun..."));
  delay(500);
  const int N = 100;
  double sx=0,sy=0,sz=0,sgx=0,sgy=0,sgz=0;
  int i2cBad = 0;   // [J4] I2C hatalı örnek sayacı
  int nanBad = 0;   // [L1] NaN/Inf örnek sayacı
  for (int i = 0; i < N; i++) {
    // [J4] Her örnek için okuma öncesi/sonrası nonSuccessCounter kontrolü;
    // hatalı örnek ortalamaya KATILMAZ
    uint16_t nsc0 = imu.nonSuccessCounter;
    float aX=imu.readFloatAccelX(), aY=imu.readFloatAccelY(), aZ=imu.readFloatAccelZ();
    float gX=imu.readFloatGyroX(),  gY=imu.readFloatGyroY(),  gZ=imu.readFloatGyroZ();
    if (imu.nonSuccessCounter != nsc0) { i2cBad++; continue; }
    // [L1] Geçersiz örnek nValid hesabına DAHİL EDİLMEZ
    if (!isfinite(aX) || !isfinite(aY) || !isfinite(aZ) ||
        !isfinite(gX) || !isfinite(gY) || !isfinite(gZ)) { nanBad++; continue; }
    sx+=aX; sy+=aY; sz+=aZ;
    sgx+=gX; sgy+=gY; sgz+=gZ;
    delay(20);
  }
  int nValid = N - i2cBad - nanBad;
  if (i2cBad > 0)
    Serial.printf("UYARI: %d ornekte I2C hatasi — ortalamaya katilmadi\n", i2cBad);
  if (nanBad > 0)
    Serial.printf("UYARI: %d ornek NaN/Inf — ortalamaya katilmadi (%d gecerli)\n", nanBad, nValid);
  if (nValid <= 0) {
    Serial.println(F("HATA: gecerli ornek yok — sonuç YOK"));
    return;
  }
  // [P1] Minimum geçerli örnek eşiği ([N1] ilkesi, N=100 -> en az 75):
  // az sayıda geçerli örnekle hesaplanan ortalama temsili değildir; birim
  // çıkarımı yanlış yönlendirebilir. diagUnitCheck kayıt yapmaz, sadece
  // bildirir; yetersiz pencerede sonuç VERİLMEZ, komut tekrar edilir.
  if (nValid < (N * 3) / 4) {
    Serial.printf("HATA: yetersiz gecerli ornek (%d/%d) — sonuç YOK, tekrar deneyin\n",
                  nValid, N);
    return;
  }
  float mx=sx/nValid, my=sy/nValid, mz=sz/nValid;
  float mgx=sgx/nValid, mgy=sgy/nValid, mgz=sgz/nValid;
  float mag = sqrtf(mx*mx+my*my+mz*mz);
  float gmag = sqrtf(mgx*mgx+mgy*mgy+mgz*mgz);
  Serial.printf("Accel: (%.4f, %.4f, %.4f) |a|=%.4f\n", mx,my,mz,mag);
  Serial.printf("Gyro : (%.4f, %.4f, %.4f) |g|=%.4f\n", mgx,mgy,mgz,gmag);
  Serial.printf("Z yönü: %s\n", mz > 0 ? "POZITIF" : "NEGATIF (kart ters?)");

  Serial.print(F("Accel tahmini: "));
  if (mag > 9.0f && mag < 11.0f) Serial.println(F("m/s2"));
  else if (mag > 0.85f && mag < 1.15f) Serial.println(F("g"));
  else if (mag > 100.0f) Serial.println(F("HAM LSB"));
  else Serial.println(F("BILINMIYOR"));

  Serial.print(F("Gyro tahmini: "));
  if (gmag < 0.5f) Serial.println(F("dps/rad/s (durgun) — KESİN DEĞİL"));
  else if (gmag < 5.0f) Serial.println(F("dps (durgun bias) — KESİN DEĞİL"));
  else if (gmag < 100.0f) Serial.println(F("BELİRSİZ — 'g' gerekli"));
  else Serial.println(F("HAM LSB olabilir — 'g' gerekli"));
  Serial.println(F(">>> Gyro birimi için 'g' ZORUNLU"));
  Serial.println(F(">>> KAYNAK DOĞRULAMA: Deneyap_6EksenAtaletselOlcumBirimi.cpp readFloatGyroX()"));
}

// ═════════════════ BATARYA ═════════════════
static bool batteryDividerLooksValid() {
  if (BAT_ADC_PIN < 0) return false;
  uint32_t sum = 0; int mn = 4095, mx = 0;
  for (int i = 0; i < 50; i++) {
    int r = analogRead(BAT_ADC_PIN);
    sum += r; if (r < mn) mn = r; if (r > mx) mx = r;
    delay(5);
  }
  uint32_t avg = sum / 50;
  Serial.printf("Batarya ADC: avg=%lu min=%d max=%d\n", avg, mn, mx);
  if ((mx - mn) > 800) return false;
  if (avg < 1500 || avg > 3500) return false;
  return true;
}
static void readBattery() {
  static unsigned long lastBatMs = 0;
  if (millis() - lastBatMs < 100) return;
  lastBatMs = millis();
  if (!batteryOk) { batV = 0; return; }
  uint32_t sum=0;
  for (int i=0;i<16;i++) sum += analogRead(BAT_ADC_PIN);
  batV = ((sum/16.0f)/BAT_ADC_MAX) * BAT_ADC_VREF * BAT_DIV_SCALE * BAT_ADC_TRIM;
}

static void calibrateBattery() {
  if (armed) { Serial.println(F("RED: ARM aktif — once DISARM")); return; }
  if (!batteryOk) { Serial.println(F("Batarya ADC gecersiz")); return; }
  Serial.println(F("Multimetre gercek voltaj (orn 12.34):"));
  unsigned long t0=millis(); String s;
  while (millis()-t0<15000) {
    while (Serial.available()) s += (char)Serial.read();
    if (s.indexOf('\n')>=0 || s.indexOf('\r')>=0) break;
    delay(20);
  }
  float real = s.toFloat();
  if (real<5.0f || real>30.0f) { Serial.println(F("Gecersiz")); return; }
  if (batV<0.5f) { Serial.println(F("ADC sifir")); return; }
  BAT_ADC_TRIM *= real/batV;
  batCalibrated = true;
  Serial.printf("TRIM=%.4f\n", BAT_ADC_TRIM);
  saveCalibToEEPROM();
}

// ═════════════════ IMU OKUMA ═════════════════
// [F3] ileri bildirim — readImu içindeki failsafe çağrısı için
static void enterFailsafe(const char *why, FaultCode code);

// [G1] Dönüş: true = okuma/geçişler geçerli, false = bu döngü bozuk (atlandı)
static bool readImu(float dt) {
  // [H2] Sayaç okumalardan ÖNCE alınır (altı read* çağrısı sırasında artabilir)
  uint16_t nsc0 = imu.nonSuccessCounter;
  float rawAx=imu.readFloatAccelX(), rawAy=imu.readFloatAccelY(), rawAz=imu.readFloatAccelZ();
  float rawGx=imu.readFloatGyroX(), rawGy=imu.readFloatGyroY(), rawGz=imu.readFloatGyroZ();

  // [F3][G3] I2C/kutuphane hatasinda NaN yayilimini engelle (FAULT_IMU_READ)
  // Davranış tanımı:
  //  - imuNanCnt: ARDIŞIK bozuk okuma sayacı (geçerli okumada sıfırlanır).
  //  - ARDIŞIK >50 bozuk okuma + ARM'lı + failsafe değil → FAULT_IMU_READ failsafe.
  //    (Tek/ara sıra bozuk okuma yalnızca o döngüyü atlatır, failsafe TETİKLEMEZ.
  //     Gerekçe: geçici I2C gürültüsünü uçuşu iptal etmeden tolere et.)
  //  - imuNanTotal [G3]: KÜMÜLATİF bozuk okuma sayacı; hiçbir koşulu yoktur,
  //    her bozuk okumada 1 artar, 't' komutunda gösterilir ve sıfırlanır.
  static int imuNanCnt = 0;
  // [H2] Kütüphane I2C hatasında NaN DEĞİL, başlatılmamış buffer çöpü döndürür
  // (readRegisterInt16: readRegisterRegion hata ile dönerse myBuffer[2] yazılmaz).
  // nonSuccessCounter kütüphanenin public hata sayacıdır; okuma öncesi/sonrası
  // karşılaştırmasıyla bu turdaki I2C hataları yakalanır ve çöp veri
  // kontrol/hesap yoluna giremez. (NaN kontrolüyle aynı tedarikten işlenir.)
  bool i2cErr = (imu.nonSuccessCounter != nsc0);
  if (i2cErr ||
      !isfinite(rawAx) || !isfinite(rawAy) || !isfinite(rawAz) ||
      !isfinite(rawGx) || !isfinite(rawGy) || !isfinite(rawGz)) {
    imuNanTotal++;
    if (++imuNanCnt > 50 && armed && !failsafe)
      enterFailsafe("FAILSAFE: IMU okuma", FAULT_IMU_READ);
    return false;
  }
  imuNanCnt = 0;

  float ax=(rawAx-offAx)/scaleAx, ay=(rawAy-offAy)/scaleAy, az=(rawAz-offAz)/scaleAz;
  float rgx=(rawGx-biasGx)*gyroScaleDps;
  float rgy=(rawGy-biasGy)*gyroScaleDps;
  float rgz=(rawGz-biasGz)*gyroScaleDps;

  // [SB2] Çip-aşağı + 90° yaw montaj: sensör değerleri gövde çerçevesine çevrilir (T1: swap+Z).
  // Negasyon büyüklüğü değiştirmez → 16g/2000dps fiziksel aralık filtresi
  // ([P2]) ve stuck kontrolu etkilenmez. aWz=((az/g0)-1)*... hesabı bu
  // noktadan SONRA gelir → az artık gövde-Z doğrultusunda → velZ/altEst
  // otomatik doğru işarette çalışır. Kalibrasyon ham uzayda olduğundan
  // EEPROM değerleri geçerli kalır ('k' gerekmez).
  imuMountTransformAccel(ax, ay, az);
  imuMountTransformGyro(rgx, rgy, rgz);

  // [J1] Donusturulmus degerler de dogrulanir: ofset/olcek islemleri (cikarma,
  // bolme, carpma) teorik olarak NaN/Inf uretebilir (orn. scale degeri bozuk
  // EEPROM verisiyle 0'a yaklaşırsa Inf; bias NaN ise sonuç NaN). Alt
  // hesaplamalara (LPF, complement filtre, stuck kontrolu, aWz) bozuk değer
  // girmeden aynı kotu-okuma tedarikine bağlanır.
  if (!isfinite(ax) || !isfinite(ay) || !isfinite(az) ||
      !isfinite(rgx) || !isfinite(rgy) || !isfinite(rgz)) {
    imuNanTotal++;
    if (++imuNanCnt > 50 && armed && !failsafe)
      enterFailsafe("FAILSAFE: IMU okuma", FAULT_IMU_READ);
    return false;
  }
  imuNanCnt = 0;

  // [P2] B-4 savunma katmani (fiziksel aralık filtresi): LSM6DSM ivme tam
  // olcek (FS) en fazla ±16g, gyro FS en fazla ±2000dps'tir. Bu sınırların
  // USTUNDEKI bir değer bu çipten fiziksel olarak GELEMEZ; kısa/bozuk I2C
  // okumada başlatılmamış buffer çöpünün belirtisidir (B-4). Böyle örnekler
  // NaN/I2C ile aynı bozuk-okuma tedarikine bağlanır; alt hesaplamalara
  // (LPF, filtre, stuck, aWz) giremez.
  //  - aLim = 16*g0: ax..az kütüphane ivme birimindedir; g0 da aynı birimden
  //    (1 veya ~9.81) olduğu için eşik birimden bağımsız doğru kalır.
  //  - Gyro eşiği yalnız gyroScaleVerified iken uygulanır: doğrulanmamış
  //    durumda gyroScaleDps=1.0 varsayımı LSB biriminde yanlış pozitif
  //    üretebilirdi.
  {
    float aLim = 16.0f * g0;
    bool rng = fabsf(ax) > aLim || fabsf(ay) > aLim || fabsf(az) > aLim;
    if (gyroScaleVerified)
      rng = rng || fabsf(rgx) > 2001.0f || fabsf(rgy) > 2001.0f || fabsf(rgz) > 2001.0f;
    if (rng) {
      imuNanTotal++;
      if (++imuNanCnt > 50 && armed && !failsafe)
        enterFailsafe("FAILSAFE: IMU okuma", FAULT_IMU_READ);
      return false;
    }
  }
  imuNanCnt = 0;

  prevGx=gx; prevGy=gy; prevGz=gz;
  gx += GYRO_LPF*(rgx-gx); gy += GYRO_LPF*(rgy-gy); gz += GYRO_LPF*(rgz-gz);

  float accR = atan2f(ay, az) * (180.0f/PI);
  float accP = atan2f(-ax, sqrtf(ay*ay+az*az+1e-6f)) * (180.0f/PI);
  roll  = CF_ALPHA*(roll + gx*dt) + (1.0f-CF_ALPHA)*accR;
  pitch = CF_ALPHA*(pitch+ gy*dt) + (1.0f-CF_ALPHA)*accP;
  yaw  += gz*dt;
  if (yaw>180.0f) yaw-=360.0f; if (yaw<-180.0f) yaw+=360.0f;

  static int stuckAccel=0, stuckGyro=0;
  if (fabsf(rawAx)<1e-6f && fabsf(rawAy)<1e-6f && fabsf(rawAz)<1e-6f) stuckAccel++; else stuckAccel=0;
  if (fabsf(rgx)<1e-6f && fabsf(rgy)<1e-6f && fabsf(rgz)<1e-6f) stuckGyro++; else stuckGyro=0;
  if (stuckAccel>25 && !failsafe && armed) enterFailsafe("FAILSAFE: accel stuck", FAULT_ACCEL_STUCK);
  if (stuckGyro>25  && !failsafe && armed) enterFailsafe("FAILSAFE: gyro stuck", FAULT_GYRO_STUCK);

  float cr=cosf(roll*PI/180.0f), cp=cosf(pitch*PI/180.0f);
  float aWz = ((az/g0)-1.0f) * cr*cp * 9.81f;
  bool stationary = (fabsf(aWz) < ZUPT_ACCEL_THRESH*9.81f) &&
                    (fabsf(gx)+fabsf(gy)+fabsf(gz) < ZUPT_GYRO_THRESH);
  if (armed && outThr>MIN_US+80) {
    aWzFilt += 0.08f*(aWz - aWzFilt);
    if (stationary && altEst < 0.05f) {
      velZ *= 0.5f; aWzFilt *= 0.3f;
      if (fabsf(velZ)<0.02f) velZ=0;
    } else {
      velZ += aWzFilt*dt;
    }
    if (fabsf(velZ)<0.05f) velZ*=0.99f;
    velZ = constrain(velZ, -3.0f, 3.0f);
    altEst += velZ*dt;
    if (altEst<0) { altEst=0; velZ*=0.5f; }
    altEst = constrain(altEst, 0.0f, 10.0f);
  } else if (!armed) {
    velZ=0; altEst=0; aWzFilt=0;
  }

#ifdef USE_BAROMETER
  if (baroOk) {
    static unsigned long lastBaroPoll = 0;
    static float lastValidBaroAlt = NAN;
    if (millis()-lastBaroPoll > 40) {
      lastBaroPoll = millis();
      float baroAlt = baro.readAltitude(1013.25f);
      bool sane = isfinite(baroAlt) && baroAlt > -500.0f && baroAlt < 10000.0f
               && (isnan(lastValidBaroAlt) || fabsf(baroAlt - lastValidBaroAlt) < 20.0f);
      if (sane) {
        lastBaroMs = millis(); baroReadingValid = true;
        lastValidBaroAlt = baroAlt;
        if (!baroBaselineSet && !armed) {
          baroBase = baroAlt; baroBaselineSet = true;
          Serial.printf("Baro baseline: %.2fm\n", baroAlt);
        }
        if (baroBaselineSet && armed) {
          float baroRel = baroAlt - baroBase;
          altEst = 0.98f*baroRel + 0.02f*altEst;
        }
      } else baroReadingValid = false;
    }
  }
#endif
  return true;
}

// [K4] calibMode kaldırıldı
static void onlineGyroBias() {
  if (armed) return;
  if (fabsf(roll)+fabsf(pitch) > 10.0f) return;
  // [S2] Eski kapı "if (|gx|+|gy|+|gz| > 4) return;" idi — gx DÜZELTİLMİŞ
  // değer olduğundan, bias bozuksa (donanımda -12.6 dps kanıtlandı) gx
  // kalıcı olarak büyük görünür ve kapı güncellemeyi sonsuza dek bloklardı
  // (kendini kilitleyen döngü). Yeni kapı bias'tan BAĞIMSIZDIR: birleşik
  // filtre açısı yerçekimine çapalandığı için duran kartta 500 ms'de
  // 2.0°'den fazla değişmez; gerçek hareket (>4°/s) ise hemen belli olur.
  static float s2pR = -1000.0f, s2pP = -1000.0f;   // ilk turda güvenli: "hareketli" varsay
  static unsigned long s2t = 0;
  static bool s2still = false;
  unsigned long s2now = millis();
  if (s2now - s2t >= 500) {
    s2t = s2now;
    s2still = (fabsf(roll - s2pR) + fabsf(pitch - s2pP) <= 2.0f);
    s2pR = roll; s2pP = pitch;
  }
  if (!s2still) return;
  const float a=0.0015f;
  // [G1] Ham gyro okumaları NaN/Inf ise bias GÜNCELLENMEZ
  // [J2] Kütüphane I2C hatasında NaN değil çöp döndürür (v1.0.2 kaynak);
  // nonSuccessCounter okuma öncesi/sonrası karşılaştırılır. I2C hatalı turda
  // bias güncellemesi REDDEDİLİR — çöp değer bias'a sızmaz.
  uint16_t nsc0 = imu.nonSuccessCounter;
  float rgx=imu.readFloatGyroX(), rgy=imu.readFloatGyroY(), rgz=imu.readFloatGyroZ();
  if (imu.nonSuccessCounter != nsc0) return;
  if (!isfinite(rgx) || !isfinite(rgy) || !isfinite(rgz)) return;
  biasGx += a*(rgx-biasGx);
  biasGy += a*(rgy-biasGy);
  biasGz += a*(rgz-biasGz);
}

static int hoverThrottle() {
  int h=HOVER_US;
  if (batV>8.0f && batV<12.4f) {
    float sag = constrain((12.4f-batV)/1.6f, 0.0f, 1.0f);
    h += (int)(55.0f*sag);
  }
  return h;
}

// ═════════════════ FAILSAFE ═════════════════
static void enterFailsafe(const char *why, FaultCode code=FAULT_NONE) {
  if (!failsafe) { Serial.println(why); lastFault=code; }
  failsafe=true; mode=MODE_FAILSAFE;
  tgtRoll=tgtPitch=tgtYawRate=0;
}

static void checkAttitudeFailsafe(unsigned long now) {
  if (!armed || failsafe) return;
  float ar=fabsf(roll), ap=fabsf(pitch);
  if (ar>FAIL_ANGLE_NOW || ap>FAIL_ANGLE_NOW) {
    if (!badNow){ badNow=true; badNowT0=now; }
    else if (now-badNowT0>FAIL_NOW_HOLD_MS) enterFailsafe("FAILSAFE: egim",FAULT_ATTITUDE);
  } else badNow=false;

  bool bad = (ar>FAIL_ANGLE||ap>FAIL_ANGLE||fabsf(gx)>FAIL_RATE||fabsf(gy)>FAIL_RATE);
  if (bad) {
    if (!badAtt){ badAtt=true; badAttT0=now; }
    else if (now-badAttT0>FAIL_HOLD_MS) enterFailsafe("FAILSAFE: kontrolsuz",FAULT_RATE);
  } else badAtt=false;

  if (batV>1.0f && batV<9.9f) enterFailsafe("FAILSAFE: batarya",FAULT_BATTERY_CRITICAL);
}

static void updateLoopStats(uint32_t dt_us) {
  loopStats.n++; loopStats.sum_us += dt_us;
  if (dt_us < loopStats.min_us) loopStats.min_us = dt_us;
  if (dt_us > loopStats.max_us) loopStats.max_us = dt_us;
  if (dt_us > DT_CRIT_US) loopStats.overruns++;
  else if (dt_us > DT_WARN_US) loopStats.warns++;
}

// ═════════════════ PID ═════════════════
static float ratePid(float err, float gyro, float prevG, float &i, float dt,
                     float kp, float ki, float kd, float ilim, bool allowI) {
  if (allowI) { i += ki*err*dt; if (i>ilim) i=ilim; if (i<-ilim) i=-ilim; }
  float d=0;
  if (dt>1e-4f) { d = -kd*(gyro-prevG)/dt; d = constrain(d,-D_LIM,D_LIM); }
  return kp*err + i + d;
}

// ═════════════ [L1] BATARYA AKIM BÜTÇESİ SINIRLAYICISI ══════════════
// 2200 mAh 30C 3S → sürekli akım tavanı 66 A. Akım sensörü yok;
// gazdan model tahmini (x_i²). Aşımında tüm motor sapmaları tek
// katsayıyla ölçeklenir (mixer geometrisi korunur).
#define BAT_CAPACITY_MAH 2200
#define BAT_C_RATING     30
#define MOTOR_I_FULL_A   40.0f   // tam gazda tek motor tahmini [A] — DONANIMDA DOĞRULANMALI
#define BAT_I_MAX_A      ((float)BAT_CAPACITY_MAH * BAT_C_RATING / 1000.0f)  // 66.0 A
static float   estIA   = 0;    // son döngüde tahmin edilen toplam akım [A]
static bool    limPrev = false;// önceki döngüde sınır aktif miydi (PID anti-windup)
static uint32_t limCount = 0;  // toplam devreye girme sayısı
static void applyCurrentBudget() {
  estIA = 0; limPrev = false;
  if (!armed || failsafe) return;
  float x1=(m1-MIN_US)*0.001f, x2=(m2-MIN_US)*0.001f;
  float x3=(m3-MIN_US)*0.001f, x4=(m4-MIN_US)*0.001f;
  float sum = MOTOR_I_FULL_A*(x1*x1 + x2*x2 + x3*x3 + x4*x4);
  estIA = sum;
  if (sum <= BAT_I_MAX_A) return;
  float sc = sqrtf(BAT_I_MAX_A / sum);
  m1 = constrain(MIN_US + (int)((m1-MIN_US)*sc), MIN_US, MAX_US);
  m2 = constrain(MIN_US + (int)((m2-MIN_US)*sc), MIN_US, MAX_US);
  m3 = constrain(MIN_US + (int)((m3-MIN_US)*sc), MIN_US, MAX_US);
  m4 = constrain(MIN_US + (int)((m4-MIN_US)*sc), MIN_US, MAX_US);
  limPrev = true; limCount++;
  static unsigned long limLogT = 0;
  unsigned long nms = millis();
  if (nms - limLogT >= 1000) { limLogT = nms;
    Serial.printf("[L1] AKIM SINIRI: est=%.1fA > %.0fA, itki b\u00fct\u00e7eye k\u0131s\u0131ld\u0131 (x%.2f)\n",
                  sum, BAT_I_MAX_A, sc);
  }
}

static void control(float dt) {
  if (!armed && motorTestId>0 && millis()<motorTestUntil) {
    m1=m2=m3=m4=MIN_US;
    if (motorTestId==1) m1=TEST_US;
    if (motorTestId==2) m2=TEST_US;
    if (motorTestId==3) m3=TEST_US;
    if (motorTestId==4) m4=TEST_US;
    return;
  }
  if (motorTestId && millis()>=motorTestUntil) { motorTestId=0; motorsMin(); }
  if (!armed) { outThr=MIN_US; m1=m2=m3=m4=MIN_US; iRoll=iPitch=iYaw=0; return; }

  int slew=THROTTLE_SLEW;
  if (failsafe) { tgtThr=MIN_US; tgtRoll=tgtPitch=tgtYawRate=0; slew=FAIL_SLEW; }

  outThr=slewTo(outThr,tgtThr,slew);
  if (outThr<=MIN_US+20) { iRoll=iPitch=iYaw=0; m1=m2=m3=m4=MIN_US; return; }

  float desR=constrain(Kp_ang*(tgtRoll-roll),  -MAX_RATE_CMD,MAX_RATE_CMD);
  float desP=constrain(Kp_ang*(tgtPitch-pitch), -MAX_RATE_CMD,MAX_RATE_CMD);
  bool sat=(m1>=MAX_US-2||m2>=MAX_US-2||m3>=MAX_US-2||m4>=MAX_US-2||
            (m1<=MIN_US+2&&m2<=MIN_US+2&&m3<=MIN_US+2&&m4<=MIN_US+2));

  float uR=ratePid(desR-gx,gx,prevGx,iRoll, dt,Kp_rate,Ki_rate,Kd_rate,80,(!sat && !limPrev));   // [L1] limPrev=anti-windup
  float uP=ratePid(desP-gy,gy,prevGy,iPitch,dt,Kp_rate,Ki_rate,Kd_rate,80,(!sat && !limPrev));   // [L1]
  float uY=ratePid(tgtYawRate-gz,gz,prevGz,iYaw,dt,Kp_yaw,Ki_yaw,0.0f,40,(!sat && !limPrev));   // [L1]

  uR=constrain(uR,-PID_OUT_LIM,PID_OUT_LIM)*MIX_ROLL;
  uP=constrain(uP,-PID_OUT_LIM,PID_OUT_LIM)*MIX_PITCH;
  uY=constrain(uY,-YAW_OUT_LIM,YAW_OUT_LIM)*MIX_YAW;
  float auth=constrain((outThr-1150)/250.0f,0.0f,1.0f);
  uR*=auth; uP*=auth; uY*=auth;

  int b=outThr;
  m1=constrain(b-(int)uR+(int)uP-(int)uY,MIN_US,MAX_US);
  m2=constrain(b-(int)uR-(int)uP+(int)uY,MIN_US,MAX_US);
  m3=constrain(b+(int)uR-(int)uP-(int)uY,MIN_US,MAX_US);
  m4=constrain(b+(int)uR+(int)uP+(int)uY,MIN_US,MAX_US);

  applyCurrentBudget();   // [L1] batarya akım bütçesi (tüm kontrol kaynakları)
}

// ═════════════════ OTO PROFİL ═════════════════
static void autoProfile(unsigned long now) {
  if (!armed || failsafe) return;
  unsigned long el=now-autoT0;
  int hov=hoverThrottle();

  if (mode==MODE_TAKEOFF) {
    float p=constrain((float)el/(float)TAKEOFF_MS,0.0f,1.0f);
    int base; float boost;
    if (p<0.5f) { base=MIN_US+(int)((hov-MIN_US)*(p*2.0f)); boost=p*2.0f; }
    else        { base=hov; boost=(1.0f-p)*2.0f; }
    tgtThr=constrain(base+(int)(TAKEOFF_PEAK_US*boost),MIN_US,MAX_US);
    tgtRoll=tgtPitch=tgtYawRate=0;
    if (el>=TAKEOFF_MS) { mode=MODE_HOVER; tgtThr=hov; Serial.println(F("Hover")); }
  } else if (mode==MODE_LAND) {
    float p=constrain((float)el/(float)LAND_MS,0.0f,1.0f);
    tgtThr=hov-(int)((hov-MIN_US)*p);
    tgtRoll=tgtPitch=tgtYawRate=0;
    if (el>=LAND_MS) {
      armed=false; mode=MODE_DISARM;
      tgtThr=outThr=MIN_US; velZ=0; altEst=0;
      Serial.println(F("Inis DISARM"));
    }
  } else if (mode==MODE_HOVER) {
    if (el>TAKEOFF_MS+3000 && altEst<0.15f && velZ<0.2f) {
      Serial.println(F("HOVER BASARISIZ LAND"));
      mode=MODE_LAND; autoT0=now; return;
    }
    int corr=0;
#ifdef USE_BAROMETER
    bool baroFresh = baroOk && baroBaselineSet && baroReadingValid &&
                     (millis() - lastBaroMs < BARO_STALE_MS);
    if (baroFresh && el>TAKEOFF_MS+500) {
      float err = 1.5f - altEst;
      corr = constrain((int)(err*80.0f), -100, 100);
    }
#else
    if (el>TAKEOFF_MS+500 && fabsf(velZ)>VEL_DEADBAND) {
      corr = constrain((int)(-VEL_KP_US*velZ), -VEL_CORR_LIM, VEL_CORR_LIM);
    }
#endif
    tgtThr=constrain(hov+corr,MIN_US+80,HOVER_US+200);
  }
}

static void disarmNow(const char* why) {
  armed=false; failsafe=false; badAtt=false; badNow=false;
  mode=MODE_DISARM; tgtThr=outThr=MIN_US; iRoll=iPitch=iYaw=0;
  velZ=0; altEst=0; motorsMin();
  Serial.println(why);
}
// ═════════════════ ESP-NOW APPLY ═════════════════
static bool applyRx(unsigned long now, const ControlPacket &pkt) {
  // AŞAMA 1: FORMAT
  if (pkt.cmd > CMD_MOTOR_TEST) return false;
  if (pkt.roll < -1000 || pkt.roll > 1000) return false;
  if (pkt.pitch < -1000 || pkt.pitch > 1000) return false;
  if (pkt.yaw < -1000 || pkt.yaw > 1000) return false;
  if (pkt.throttle < 1000 || pkt.throttle > 2000) return false;
  if (pkt.killSequence > 10) return false;

  // AŞAMA 2: SIRA NUMARASI  [K1]
  if (pkt.seq == 0) {
    // [T1] İmzalı delta — lastSeqAt taze millis() ile gelecekte kalabilir
    if (seqSeen && ((long)(now - lastSeqAt) < (long)SEQ_RESYNC_MS)) {
      return false;
    }
    if (seqSeen) {
      Serial.println(F("ESP-NOW: seq==0 → yeni oturum (reboot)"));
    }
    seqSeen = true;
    lastSeq = 0;
    lastSeqAt = now;
  } else {
    if (seqSeen) {
      int32_t delta = (int32_t)pkt.seq - (int32_t)lastSeq;
      // [K1] Replay: küçük geri sıçrama (delta<=0 ve |delta|<=1000)
      if (delta <= 0 && delta >= -SEQ_JUMP_THRESHOLD) {
        return false;
      }
      // [K1] Büyük geri sıçrama = yeni oturum (gönderen restart, seq sıfırdan değil)
      if (delta < -SEQ_JUMP_THRESHOLD) {
        Serial.printf("ESP-NOW: seq jump %u→%u (yeni oturum)\n", lastSeq, pkt.seq);
      }
    }
    lastSeq = pkt.seq;
    seqSeen = true;
    lastSeqAt = now;
  }

  // AŞAMA 3: BAĞLANTI TAZE
  lastRxMs = now;

  // AŞAMA 4: KOMUT UYGULA
  bool killCmd = (pkt.cmd == CMD_KILL || pkt.killSequence >= 5);
  if (killCmd) {
    if (!killLatched) disarmNow("KILL");
    killLatched = true; lastFault = FAULT_KILL; return true;
  }
  if (pkt.killSequence == 0) killLatched = false;

  if (pkt.cmd == CMD_DISARM) { disarmNow("DISARM"); armRejectReason = ""; return true; }
  if (pkt.cmd == CMD_MOTOR_TEST && !armed) {
    int motorId = (int)pkt.throttle - 1000;   // protokol: throttle = 1000 + motor no (1..4)
    if (motorId < 1 || motorId > 4) {
      Serial.printf("MOTOR TEST: gecersiz motor no (%d)\n", (int)pkt.throttle);
      return true;
    }
    Serial.println(F("MOTOR TEST — PERVANELERI SOK"));
    motorTestId = motorId;
    motorTestUntil = now + 1200; return true;
  }
  if (pkt.cmd == CMD_ARM && !armed) {
    armRejectReason = "";                    // [K6] her ARM denemesinde tazele
    if (!calibOk)           { armRejectReason="kalib yok";        Serial.println(F("ARM: kalib yok")); return true; }
    // [K3] Gyro scale doğrulama ('g') zorunluluğu YALNIZ FPV modunda
    // kaldırıldı (kullanıcı talebi); kalibOk hâlâ ZORUNLU. Normal (web)
    // modda zorunluluk AYNEN korunur.
    if (!gyroScaleVerified) {
      if (!fpvMode) { armRejectReason="gyro scale dogrulanmadi"; Serial.println(F("ARM: gyro scale dogrulanmadi")); return true; }
      Serial.println(F("[K3] FPV ARM: gyro scale dogrulamasi atlandi (yalniz FPV yolu)"));
    }
    if (killLatched)        { armRejectReason="kill latch";       Serial.println(F("ARM: kill latch")); return true; }
    if (!escReady)          { armRejectReason="ESC hazir degil";  Serial.println(F("ARM: ESC hazir degil")); return true; }
    if (pkt.throttle > ARM_MAX_THR) { armRejectReason="gaz bosta"; Serial.println(F("ARM: gaz sifir degil")); return true; }
    // [K5] Eğim şartı (ARM_MAX_TILT) YALNIZ NORMAL modda; FPV'de KALDIRILDI
    // (kullanıcı talebi: eğik montaj/test konumunda ARM engellenmesin).
    // FPV'de kalan şartlar: calibOk, killLatched, escReady, gaz boşta.
    if (!fpvMode && (fabsf(roll) > ARM_MAX_TILT || fabsf(pitch) > ARM_MAX_TILT)) {
      armRejectReason="kart duz degil"; Serial.println(F("ARM: kart duz degil")); return true;
    }
    armed = true; failsafe = false; mode = MODE_MANUAL; armRejectReason = "";
    tgtThr = outThr = MIN_US; iRoll = iPitch = iYaw = 0;
    velZ = 0; altEst = 0; aWzFilt = 0; lastGoodControl = now;
    Serial.println(F("ARM")); return true;
  }
  if (!armed || failsafe) return true;

  if (pkt.cmd == CMD_TAKEOFF && (mode == MODE_MANUAL || mode == MODE_HOVER)) {
    if (fabsf(roll) > ARM_MAX_TILT || fabsf(pitch) > ARM_MAX_TILT) {
      Serial.println(F("Kalkis: egim")); return true;
    }
    mode = MODE_TAKEOFF; autoT0 = now;
    velZ = 0; altEst = 0; aWzFilt = 0;
    Serial.println(F("Kalkis")); return true;
  }
  if (pkt.cmd == CMD_LAND && mode != MODE_DISARM) {
    mode = MODE_LAND; autoT0 = now;
    Serial.println(F("Inis")); return true;
  }
  if (mode == MODE_MANUAL || mode == MODE_HOVER) {
    bool stick = (abs(pkt.roll) > STICK_DZ_RP) || (abs(pkt.pitch) > STICK_DZ_RP) ||
                 (abs(pkt.yaw) > STICK_DZ_Y) || (abs(pkt.throttle - HOVER_US) > STICK_DZ_THR);
    if (mode == MODE_HOVER && stick) mode = MODE_MANUAL;
    tgtRoll = constrain(pkt.roll / 1000.0f * MAX_ANGLE_CMD, -MAX_ANGLE_CMD, MAX_ANGLE_CMD);
    tgtPitch = constrain(pkt.pitch / 1000.0f * MAX_ANGLE_CMD, -MAX_ANGLE_CMD, MAX_ANGLE_CMD);
    tgtYawRate = constrain(pkt.yaw / 1000.0f * MAX_YAW_RATE, -MAX_YAW_RATE, MAX_YAW_RATE);
    if (mode == MODE_MANUAL) tgtThr = constrain((int)pkt.throttle, MIN_US, MAX_US);
  }
  return true;
}

// ═════════════════ FPV MODÜLÜ [FP1]–[FP5] ═════════════════
// SBUS (MC6REV2 alıcı, D3/GPIO44 [SB1], 100000 baud 8E2, UART RX invert) →
// MEVCUT applyRx() köprüsü. Yalnızca fpvMode==true iken rcFeed() çağrılır.
// applyRx'in ARM şartları, kill latch, seq kuralları ve RC_TIMEOUT failsafe
// aynen geçerlidir; applyRx'e DOKUNULMADI. [FP4] Yeni failsafe kodu YOK:
// sinyal kaybında besleme durur, mevcut enterFailsafe yolu tetiklenir.

// [FP1] Bloklamayan SBUS bayt akışı. 0x0F senkronu; 25 bayt; son bayt 0x00
// değilse çerçeve geçersiz. Serial1.available() kadar okur, beklemez.
// 11-bit çözümleme (STANDART SBUS dizilimi — taslaktaki sh=(c%8)*11 formülü
// HATALIYDI: sh 77'ye kadar çıkıyor, 32-bit acc'te UB + yanlış kanal.
// Doğrusu: byteOfs=(c*11)/8, bitOfs=(c*11)%8; c=15'te p[22]=sbusBuf[23]
// (bayrak baytı) okunur ama maskelenir — dizi sınırı aşılır, güvenli.
static bool sbusReadFrame() {
  bool gotFrame = false;
  while (Serial1.available() > 0) {
    uint8_t b = (uint8_t)Serial1.read();
    if (sbusIdx == 0) {
      if (b != 0x0F) continue;              // başlangıç baytı bekle
      sbusBuf[sbusIdx++] = b;
      continue;
    }
    sbusBuf[sbusIdx++] = b;
    if (sbusIdx < 25) continue;
    sbusIdx = 0;                            // 25 bayt tamam — doğrula
    if (sbusBuf[24] != 0x00) continue;      // son bayt 0x00 değil → geçersiz
    const uint8_t *p = &sbusBuf[1];         // 22 bayt kanal verisi (bayt 1..22)
    for (uint8_t c = 0; c < 16; c++) {
      uint8_t  byteOfs = (uint8_t)((c * 11) / 8);
      uint16_t bitOfs  = (uint16_t)((c * 11) % 8);
      uint32_t acc = (uint32_t)p[byteOfs]
                   | ((uint32_t)p[byteOfs + 1] << 8)
                   | ((uint32_t)p[byteOfs + 2] << 16);
      rcCh[c] = (uint16_t)((acc >> bitOfs) & 0x07FF);
    }
    uint8_t flags = sbusBuf[23];
    sbusFailsafe  = (flags & 0x04) != 0;    // bit2: FAILSAFE   [FP4]
    sbusFrmLost   = (flags & 0x08) != 0;    // bit3: FRAME LOST
    sbusRxOK      = !sbusFailsafe;
    rcLastFrameMs = millis();
    rcFrameCount++;
    gotFrame = true;
  }
  return gotFrame;
}

// [FP3] Ham kanal [-1000,1000] eksen dönüşümü (clamp'li lineer).
// Yön terslikleri 'r' komutuyla DONANIMDA doğrulanır (UNVERIFIED).
static inline int16_t rcAxis(uint16_t raw) {
  if (raw < RC_MIN_RAW) raw = RC_MIN_RAW;
  if (raw > RC_MAX_RAW) raw = RC_MAX_RAW;
  int32_t v = ((int32_t)(raw - RC_MIN_RAW) * 2000) / (RC_MAX_RAW - RC_MIN_RAW) - 1000;
  if (v >  1000) v =  1000;
  if (v < -1000) v = -1000;
  return (int16_t)v;
}

// [FP3] Gaz dönüşümü: ham < RC_THR_LOW(400) → 1000 (ARM ≤1030 güvencesi);
// aksi halde [1000,2000] lineer.
static inline uint16_t rcThrottle(uint16_t raw) {
  if (raw < RC_THR_LOW) return 1000;
  if (raw < RC_MIN_RAW) raw = RC_MIN_RAW;
  if (raw > RC_MAX_RAW) raw = RC_MAX_RAW;
  int32_t v = 1000 + ((int32_t)(raw - RC_MIN_RAW) * 1000) / (RC_MAX_RAW - RC_MIN_RAW);
  if (v > 2000) v = 2000;
  return (uint16_t)v;
}

// [FP3] Anahtar → komut kenar algılama. Dönüş: CMD_* veya -1 (komut yok).
// [K2] CH5 ARM/DISARM kenarı KALDIRILDI — ARM/DISARM artık yalnız web'den
// ([K1]); kumanda yalnız kontrol (CH1-CH4) + CH6 KALKIŞ/İNİŞ üretir.
// CH6 (RC_CH_AUX): >1500 → KALKIŞ(1), <1200 → İNİŞ(2), arası nötr —
// kenarda bir kez; nötre dönüş komut üretmez.
// prevCh6State==-1 (FPV moduna girişte set edilir) İLK çerçevede komut
// üretmez → güç açılışında kazara KALKIŞ/İNİŞ koruması [FP2].
static int8_t rcSwitchCmd() {
  int8_t cmd = -1;

  int8_t s6;
  if      (rcCh[RC_CH_AUX - 1] > 1500) s6 = 2;   // KALKIŞ
  else if (rcCh[RC_CH_AUX - 1] < 1200) s6 = 0;   // İNİŞ
  else                                 s6 = 1;   // NÖTR
  if (s6 != prevCh6State) {
    if (prevCh6State != -1) {
      if      (s6 == 2) cmd = CMD_TAKEOFF;
      else if (s6 == 0) cmd = CMD_LAND;
      // nötre dönüş komut üretmez
    }
    prevCh6State = s6;
  }

  return cmd;
}

// [FP3] FPV modunun döngü beslemesi — loop'ta web self-stream'inin YERINE
// geçer (Bölüm 8). Tek kontrol kaynağı SBUS [FP5]. Sinyal yoksa veya alıcı
// FAILSAFE bayrağıdaysa applyRx BESLEMEZ → mevcut RC_TIMEOUT_MS(500) +
// enterFailsafe yolu kendi kendine tetiklenir [FP4].
// [K6] rcFeed artık YALNIZ RC (SBUS) beslemesi: web ARM/DISARM/KILL handleCmd
// içinde DOĞRUDAN applyRx'e verilir (senkron, seq=lastSeq+1 → replay koruması
// asla reddetmez; kuyruk/TTL/SBUS çerçevesi bekleme yok).
static void rcFeed(uint32_t now) {
  sbusReadFrame();

  if (!sbusRxOK) return;                       // applyRx BESLEMEZ → failsafe yolu [FP4]
  if ((uint32_t)(now - rcLastFrameMs) > RC_STALE_MS) {
    sbusRxOK = false;
    return;
  }

  ControlPacket pkt = {};
  int8_t cmd = rcSwitchCmd();
  pkt.cmd          = (cmd >= 0) ? (uint8_t)cmd : CMD_MANUAL;
  pkt.roll         = rcAxis(rcCh[0]);          // CH1 → ROLL
  pkt.pitch        = rcAxis(rcCh[1]);          // CH2 → PITCH
  pkt.throttle     = (int16_t)rcThrottle(rcCh[2]); // CH3 → GAZ
  pkt.yaw          = rcAxis(rcCh[3]);          // CH4 → YAW
  pkt.killSequence = 1;                        // KILL yalnız web PANİK (değişmez)
  pkt.seq          = rcSeq;                    // 0 ASLA; 1'den başlar [FP3]
  if (++rcSeq == 0) rcSeq = 1;
  applyRx(now, pkt);                           // [FP3] MEVCUT yol
}

// ═════════════════ ESP-NOW CALLBACKS ═════════════════
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (info == nullptr) return;
  if (info->src_addr == nullptr) return;
  if (data == nullptr) return;
  if (len != (int)sizeof(ControlPacket)) return;
  if (memcmp(info->src_addr, groundMac, 6) != 0) return;

  ControlPacket pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (crc16(data, sizeof(pkt) - sizeof(uint16_t)) != pkt.crc) return;

  unsigned long now = millis();
  if (now - lastRxAt < RX_RATE_LIMIT_MS) return;
  lastRxAt = now;
  if (info->rx_ctrl) lastRssi = info->rx_ctrl->rssi;

  portENTER_CRITICAL(&rxMux);
  uint8_t idx = rxWrite ^ 1;
  memcpy(&rxBuf[idx], data, sizeof(pkt));
  rxWrite = idx; rxNew = true;
  portEXIT_CRITICAL(&rxMux);
}

// [G2] Asenkron gönderim sonucu sayacı — hem callback hem ana döngü
// erişimi portENTER_CRITICAL ile korunur (ESP32'de kritik bölüm interrupt
// maskeleme yapar, farklı görev/ISR bağlamından güvenlidir).
static void txAckUpdate(esp_now_send_status_t st) {
  portENTER_CRITICAL(&txStatMux);
  if (st == ESP_NOW_SEND_SUCCESS) espNowAckOk++; else espNowAckFail++;
  portEXIT_CRITICAL(&txStatMux);
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  static void onSent(const wifi_tx_info_t *info, esp_now_send_status_t st) {
    (void)info;
    txAckUpdate(st);
  }
#else
  static void onSent(const uint8_t *mac, esp_now_send_status_t st) {
    (void)mac;
    txAckUpdate(st);
  }
#endif

static void sendTel() {
  TelemetryPacket tx={};
  tx.roll=roll; tx.pitch=pitch; tx.yaw=yaw;
  tx.m1=m1; tx.m2=m2; tx.m3=m3; tx.m4=m4;
  tx.armed=armed?1:0; tx.mode=mode; tx.fault=(uint8_t)lastFault;
  tx.rssi=lastRssi;
  tx.battery_cV=(batV>0.5f)?(uint16_t)(batV*100.0f):0;
  tx.t_ms=millis(); tx.alt_est_m=altEst; tx.vel_z_mps=velZ;
#ifdef USE_BAROMETER
  bool fresh = baroOk && baroBaselineSet && baroReadingValid &&
               (millis() - lastBaroMs < BARO_STALE_MS);
  tx.alt_valid = (fresh && armed) ? 1 : 0;
#else
  tx.alt_valid = 0;
#endif
  tx.seq_ack=lastSeq;
  tx.dt_max_us = (uint16_t)min((uint32_t)60000,loopStats.max_us);
  tx.dt_overruns = loopStats.overruns;
  tx.crc = crc16((const uint8_t*)&tx, sizeof(tx)-sizeof(uint16_t));
  if (esp_now_send(groundMac,(uint8_t*)&tx,sizeof(tx)) != ESP_OK) espNowTxErr++;
}

// ═════════════════ SERIAL ═════════════════
// ============ USB/PC-KONSOL KOMUT YOLU [W2] ============
// PC-KONSOL'dan 'W' ile baslayan CSV satirlari toplanir:
//   W <cmd>,<roll>,<pitch>,<yaw>,<throttle>,<killSequence>,<seq>\n
// cmd: 0=MANUAL 1=TAKEOFF 2=LAND 3=ARM 4=DISARM 5=KILL 6=MOTOR_TEST
// killSequence: 1..4 normal, >=5 KILL latch, 0 latch temizle
// seq: 0 ASLA gonderilmez; artan; PC restart olursa buyuk geri sicrama
//      applyRx'te zaten "yeni oturum" olarak islenir.
// Komut MEVCUT applyRx() uzerinden uygulanir: ARM sartlari, kill latch,
// seq kurallari, RC_TIMEOUT failsafe aynen gecer. applyRx'e
// DOKUNULMAMISTIR. Gecersiz degerler applyRx tarafindan reddedilir ve
// lastRxMs guncellenmez -> bozuk veri dronu canli tutamaz.
// [FP5] FPV modunda USB kontrol yolu REDDEDİLİR (tek kontrol kaynağı SBUS).
static const uint8_t WEB_LINE_MAX = 40;
static char    webLine[WEB_LINE_MAX];
static uint8_t webLen = 0;
static bool    webActive = false;

static void webCmdLine(const char* s) {
  if (fpvMode) {                              // [FP5]
    Serial.println(F("W: FPV modunda USB kontrol reddedildi"));
    return;
  }
  int cmd=0, r=0, p=0, y=0, thr=0, ks=0;
  unsigned long seq=0;
  if (sscanf(s, "%d,%d,%d,%d,%d,%d,%lu", &cmd,&r,&p,&y,&thr,&ks,&seq) != 7) {
    Serial.println(F("W: cozumleme hatasi (7 alan bekleniyor)"));
    return;
  }
  ControlPacket pkt = {};
  pkt.cmd          = (uint8_t)cmd;
  pkt.roll         = (int16_t)r;
  pkt.pitch        = (int16_t)p;
  pkt.yaw          = (int16_t)y;
  pkt.throttle     = (int16_t)thr;
  pkt.killSequence = (uint8_t)ks;
  pkt.seq          = (uint16_t)seq;
  pkt.crc          = 0;  // [W2] CRC denetimi ESP-NOW callback'indedir; USB'de
                         // applyRx'in aralik denetimleri devrededir.
  applyRx(millis(), pkt);
}

// ============ WEB / PC-KONSOL [AP1][AP2] ============
// Kablosuz arayuz: PC -> FLY-KONSOL AP -> http://192.168.4.1
// Tum komutlar MEVCUT applyRx() uzerinden uygulanir (ARM sartlari, kill
// latch, seq, araliklar aynen; applyRx'e dokunulmamistir).
static const unsigned long WEBCTL_MS = 400;   // [AP2][AP7] tazelik penceresi (< RC_TIMEOUT 500; HTTP jitter payi)
static WebServer server(80);
static int           webThr=1000, webRoll=0, webPitch=0, webYaw=0;
static uint16_t      webSeq=10000;
static unsigned long webCtlUntil=0, webCtlT=0;
static volatile char webDiagChar=0;           // [AP3] yalniz s/t/i/u

static uint16_t webNextSeq() { if (++webSeq>65530) webSeq=10000; return webSeq; }

// [AP5][AP6][AP7][AP8][FP6] Gomulu arayuz: PC-KONSOL V1.3.0
// V1.2.0 degisiklikleri ([FP6]): + "FPV" sekmesi (yalnizca telemetri + RC
// link rozetleri + CH1..CH6 ham barlari + mod gecis dugmeleri), header'da
// FPV rozeti, SSS + donanim tablolarina FPV/RC alici satirlari, FPV modunda
// heartbeat + web watchdog + sendCmd sessizlestirme, ARM butonu fpv'de
// kilitli. Slider'lar FPV sekmesinde YOK; kontrol yolu degismedi.
// V1.3.0 degisiklikleri ([K1]): FPV'de ARM/DISARM kilidi KALDIRILDI —
// Ucus sekmesi ARM/DISARM butonlari FPV'de de aktif + FPV sekmesine
// ARM/DISARM butonlari eklendi; FPV'de on-kosul listesi ver=1 istemez
// ([K3]) ve gaz kontrolu SBUS CH3'ten yapilir; CH5 bar etiketi "bos" [K2].
static const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="tr"><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>PC-KONSOL V1.3.0 — FLY</title><style>
:root{--bg:#0f1216;--p:#181d24;--p2:#1f2630;--ln:#2b3542;--tx:#d7e0ea;--dm:#8a99ab;--ok:#37c26a;--wa:#e0a83a;--er:#e04b4b;--ac:#3aa0e0}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--tx);font:14px/1.45 "Segoe UI",Arial,sans-serif}
header{display:flex;align-items:center;gap:10px;padding:10px 14px;background:var(--p);border-bottom:1px solid var(--ln);flex-wrap:wrap}
h1{font-size:16px;margin:0}
.bd{padding:3px 10px;border-radius:12px;font-size:12px;background:var(--p2);border:1px solid var(--ln)}
.bd.on{color:#0f1216;background:var(--ok);border-color:var(--ok)}.bd.kl{background:var(--er);border-color:var(--er);color:#fff}
nav{display:flex;gap:4px;padding:8px 14px 0;background:var(--p)}
nav button{border-radius:8px 8px 0 0;border-bottom:none;background:0;color:var(--dm)}
nav button.act{background:var(--bg);color:var(--tx);border-color:var(--ln)}
button{background:var(--p2);color:var(--tx);border:1px solid var(--ln);border-radius:6px;padding:7px 13px;cursor:pointer}
button:disabled{opacity:.4;cursor:not-allowed}
.pri{background:#1c4a6e;border-color:#2b6a9a}.dgr{background:#c22f2f;border-color:#e05555;color:#fff;font-weight:700}
main{padding:12px 14px 30px}.tab{display:none}.tab.act{display:block}
.pn{background:var(--p);border:1px solid var(--ln);border-radius:10px;padding:11px 13px;margin-bottom:12px}
.pn h2{margin:0 0 9px;font-size:13px;color:var(--ac);text-transform:uppercase}
.gr{display:grid;grid-template-columns:repeat(auto-fill,minmax(100px,1fr));gap:7px}
.c{background:var(--p2);border:1px solid var(--ln);border-radius:8px;padding:7px 9px}
.c .k{font-size:11px;color:var(--dm)}.c .v{font-size:18px;font-weight:600}
.c.ok .v{color:var(--ok)}.c.er .v{color:var(--er)}.c.wa .v{color:var(--wa)}
.sl{margin:9px 0}.sl label{display:flex;justify-content:space-between;font-size:12px;color:var(--dm)}
input[type=range]{width:100%}.row{display:flex;gap:8px;flex-wrap:wrap;margin:8px 0}
.bar{height:10px;background:var(--p2);border:1px solid var(--ln);border-radius:5px;overflow:hidden}
.fill{height:100%;width:0;background:var(--ac);transition:width .15s}
ul.ck{list-style:none;margin:0;padding:0}ul.ck li{padding:4px 8px;border-radius:6px;margin:3px 0;font-size:13px;background:var(--p2)}
li.pss{color:var(--ok)}li.fal{color:var(--er)}
#pan{width:100%;padding:13px;font-size:16px}
#lg{background:#0a0d10;border:1px solid var(--ln);border-radius:8px;height:150px;overflow-y:auto;padding:7px;font:11px Consolas,monospace;color:#9fb3c8;white-space:pre-wrap}
.big{display:none;font-size:17px;font-weight:700;color:var(--er);border:1px solid var(--er);border-radius:8px;padding:8px;margin-bottom:10px;text-align:center}
.big.show{display:block}table{border-collapse:collapse;width:100%;font-size:13px}
td,th{border:1px solid var(--ln);padding:5px 8px;text-align:left}th{background:var(--p2);color:var(--ac)}
.h{color:var(--dm);font-size:12px;margin:6px 0}code{background:var(--p2);padding:1px 5px;border-radius:4px;font-size:12px}
</style></head><body>
<header><h1>PC-KONSOL V1.3.0</h1>
<span class="bd" id="bArm">arm=—</span><span class="bd" id="bKill">KİLİT KAPALI</span>
<span class="bd" id="bFw">FW: ?</span><span class="bd" id="bBat">bat=?</span><span class="bd" id="bWeb">akis=?</span>
<span class="bd" id="bFpv" style="display:none;background:var(--wa);border-color:var(--wa);color:#0f1216">FPV AKTİF</span></header>
<nav><button class="act" data-t="f">Uçuş</button><button data-t="p">FPV</button><button data-t="h">Kurulum &amp; SSS</button><button data-t="i">Kart &amp; Drone</button></nav>
<main>
<div class="tab act" id="f">
<div class="big" id="wrn">⚠ TELEMETRİ YOK — FLY 500 ms içinde FAILSAFE'e girer.</div>
<div class="pn"><h2>Telemetri</h2><div class="gr">
<div class="c"><div class="k">Roll °</div><div class="v" id="vR">—</div></div>
<div class="c"><div class="k">Pitch °</div><div class="v" id="vP">—</div></div>
<div class="c"><div class="k">Yaw °</div><div class="v" id="vY">—</div></div>
<div class="c"><div class="k">gx</div><div class="v" id="vGx">—</div></div>
<div class="c"><div class="k">Gaz µs</div><div class="v" id="vT">—</div></div>
<div class="c" id="cM"><div class="k">Mod</div><div class="v" id="vM">—</div></div>
<div class="c" id="cA"><div class="k">ARM</div><div class="v" id="vA">—</div></div>
<div class="c" id="cF"><div class="k">Hata</div><div class="v" id="vF">—</div></div>
<div class="c"><div class="k">Alt m</div><div class="v" id="vAl">—</div></div>
<div class="c"><div class="k">VelZ</div><div class="v" id="vV">—</div></div>
<div class="c" id="cC"><div class="k">Kalib</div><div class="v" id="vC">—</div></div>
<div class="c" id="cVr"><div class="k">Gyro Doğr.</div><div class="v" id="vVr">—</div></div>
</div><div class="h">M1 <b id="v1">—</b> M2 <b id="v2">—</b> M3 <b id="v3">—</b> M4 <b id="v4">—</b> µs · bat=0.00 normal (bölücü yok — süreyi ELLE say)</div></div>
<div class="pn"><h2>Manuel Kontrol</h2>
<div class="sl"><label>Gaz <b id="lT">1000</b></label><input type="range" id="sT" min="1000" max="2000" value="1000" step="5"></div>
<div class="sl"><label>Roll <b id="lR">0</b></label><input type="range" id="sR" min="-1000" max="1000" value="0" step="25"></div>
<div class="sl"><label>Pitch <b id="lP">0</b></label><input type="range" id="sP" min="-1000" max="1000" value="0" step="25"></div>
<div class="sl"><label>Yaw <b id="lY">0</b></label><input type="range" id="sY" min="-1000" max="1000" value="0" step="25"></div>
<div class="row"><button id="bN">NÖTRLE</button><button id="bTo">TAKEOFF</button><button id="bLd">LAND</button></div>
<div class="h">Uçuş sırasında sekmeyi arka plana ALMA: tarayıcı zamanlayıcıları yavaşlar, 400 ms tazelik penceresi dolar ve FLY failsafe'e girer (bilinçli emniyet).</div></div>
<div class="pn"><h2>ARM Ön Kontrolü</h2><ul class="ck" id="pc"></ul>
<div class="row"><button id="bA" class="pri" disabled>ARM</button><button id="bD" disabled>DISARM</button></div></div>
<div class="pn"><h2>ACİL</h2><button id="pan" class="dgr">🛑 PANİK / KILL</button>
<div class="row"><button id="bU" disabled>Kilidi Aç</button></div></div>
<div class="pn"><h2>Motor Testi</h2>
<label class="h" style="color:var(--wa)"><input type="checkbox" id="pr"> Pervaneler SÖKÜLDÜ — onaylıyorum</label>
<div class="row"><button class="mt" data-m="1" disabled>M1</button><button class="mt" data-m="2" disabled>M2</button><button class="mt" data-m="3" disabled>M3</button><button class="mt" data-m="4" disabled>M4</button></div></div>
<div class="pn"><h2>Tanılama (bloklamaz)</h2><div class="row">
<button class="dg" data-c="s">s Durum</button><button class="dg" data-c="t">t Döngü</button>
<button class="dg" data-c="i">i Ham IMU</button><button class="dg" data-c="u">u Birim</button></div>
<div class="h">Çıktılar USB seri günlüğüne yazılır (WiFi'den görünmez). <b>g ve k interaktiftir — yalnız USB'den</b> (IDE monitörü veya PC-KONSOL V1.0.0 dosyası). Her açılışta ARM'den önce bir kez g ZORUNLU. <b>r</b>: SBUS kanal izleme (FPV sekmesi).</div></div>
<div class="pn"><h2>Günlük</h2><div id="lg"></div></div>
</div>
<div class="tab" id="p">
<div class="pn"><h2>FPV Modu — Kumanda Kontrolü (SBUS)</h2>
<div class="h">FPV modunda <b>kontrol kumandadır</b> (CH1–CH4 + CH6 KALKIŞ/İNİŞ): web slider'ları, heartbeat ve USB 'W' komutları devre dışıdır. <b>ARM/DISARM PC'den verilir</b> (aşağıdaki butonlar veya Uçuş sekmesi) [K1]. <b>PANİK butonu (Uçuş sekmesi) çalışmaya devam eder.</b> Failsafe değişmedi: sinyal kesilirse ~500 ms içinde emniyete girer. ARM şartları: SBUS canlı, kumanda gazı boşta, kart düz, KİLİT kapalı.</div>
<div class="row"><button id="fpvOn" class="pri">FPV MODUNA GEÇ</button><button id="fpvOff" disabled>FPV MODUNDAN ÇIK</button></div>
<div class="row"><button id="fpvArm" class="pri" disabled>ARM</button><button id="fpvDisarm" disabled>DISARM</button></div>
<div class="h">ARM aktifken geçiş reddedilir (önce DISARM). Mod EEPROM'a yazılmaz; her açılışta FPV kapalı başlar.</div>
</div>
<div class="pn"><h2>RC Bağlantı</h2><div class="gr">
<div class="c" id="cRl"><div class="k">RC Link</div><div class="v" id="vRl">—</div></div>
<div class="c" id="cRf"><div class="k">Alıcı Failsafe</div><div class="v" id="vRf">—</div></div>
<div class="c"><div class="k">Çerçeve</div><div class="v" id="vFc">—</div></div>
<div class="c" id="cM2"><div class="k">Mod</div><div class="v" id="vM2">—</div></div>
<div class="c" id="cA2"><div class="k">ARM</div><div class="v" id="vA2">—</div></div>
<div class="c" id="cF2"><div class="k">Hata</div><div class="v" id="vF2">—</div></div>
</div></div>
<div class="pn"><h2>Kanal Değerleri (ham 172–1811)</h2>
<div class="h">Kanal→işlev eşlemesi kod varsayımıdır; kumandada terslik görürse 'r' seri çıktısıyla karşılaştırın (DONANIMDA DOĞRULANMALI).</div>
<div class="sl"><label>CH1 · Roll <b id="vC1">—</b></label><div class="bar"><div class="fill" id="bC1"></div></div></div>
<div class="sl"><label>CH2 · Pitch <b id="vC2">—</b></label><div class="bar"><div class="fill" id="bC2"></div></div></div>
<div class="sl"><label>CH3 · Gaz <b id="vC3">—</b></label><div class="bar"><div class="fill" id="bC3"></div></div></div>
<div class="sl"><label>CH4 · Yaw <b id="vC4">—</b></label><div class="bar"><div class="fill" id="bC4"></div></div></div>
<div class="sl"><label>CH5 · (boş — ARM web'den [K2]) <b id="vC5">—</b></label><div class="bar"><div class="fill" id="bC5"></div></div></div>
<div class="sl"><label>CH6 · KALKIŞ/NÖTR/İNİŞ <b id="vC6">—</b></label><div class="bar"><div class="fill" id="bC6"></div></div></div>
</div>
<div class="pn"><h2>Seri İzleme</h2><div class="h">Seri monitörde <b>r</b> komutu: CH1..CH8 ham değerleri + FAILSAFE/LOST bayrakları + çerçeve sayacı (~70/sn). DISARM'da da çalışır — kumanda kablolamasını pervanesiz doğrulamak için kullanın.</div></div>
</div>
<div class="tab" id="h">
<div class="pn"><h2>Bağlantı</h2><ol><li>PC'nin WiFi'sini <b>FLY-KONSOL</b> ağına bağla (şifre 12345678).</li>
<li>Tarayıcıdan <b>http://192.168.4.1</b> aç.</li><li>Telemetri 5 Hz akar; komutlar kartın applyRx() denetiminden geçer.</li></ol></div>
<div class="pn"><h2>SSS</h2><table>
<tr><th>Sorun</th><th>Çözüm</th></tr>
<tr><td>cal=0</td><td>Kalibrasyon yok → USB'den k (6-poz). Kod yüklemesi EEPROM'u silmez.</td></tr>
<tr><td>ver=0</td><td>Her açılışta bir kez g — USB'den (interaktif).</td></tr>
<tr><td>FAILSAFE: radyo timeout</td><td>Komut akışı 500 ms kesildi. DISARM gönder, bağlantıyı yenile. Bu KORUMADIR.</td></tr>
<tr><td>Uçarken web kesildi</td><td>Drone 500 ms içinde kendini emniyete alır; panik yok. Yaklaş, yeniden bağlan.</td></tr>
<tr><td>bat=0.00</td><td>Normal — bölücü yok; süreyi elle say (3S 2200 mAh ~4-6 dk agresif).</td></tr>
<tr><td>Sekme arka planda</td><td>YASAK (uçuşta): tarayıcı kısıtlar, tazelik penceresi dolar, failsafe.</td></tr>
<tr><td>FPV modu</td><td>Kontrol kumandada (SBUS). Web komutları reddedilir (PANİK hariç). Acil: CH5 aşağı = DISARM. Sinyal yoksa ~500 ms'de failsafe.</td></tr>
<tr><td>RC Link YOK</td><td>Kablolu mu (D3 [SB1], isteğe bağlı 1k seri, GND ortak)? Alıcı beslemesi kart 5V pininde mi? Seri 'r' çerçeve sayacı artıyor mu?</td></tr>
</table></div>
<div class="pn"><h2>Uçuş Öncesi</h2><ul><li>ARM listesi tamamen yeşil.</li><li>Gaz 1000'de; kalkışta yavaş aç.</li><li>PANİK düğmesinin yerini bil.</li><li>Batarya tam şarj, pervaneli testte mesafe.</li></ul></div>
</div>
<div class="tab" id="i">
<div class="pn"><h2>Donanım</h2><table>
<tr><th>Bileşen</th><th>Bilgi</th></tr>
<tr><td>Kart</td><td>Deneyap Kart v2 (ESP32-S3)</td></tr>
<tr><td>IMU</td><td>LSM6DSM, I2C 0x6A/0x6B, Deneyap kütüphanesi 1.0.2</td></tr>
<tr><td>ESC/Motor</td><td>4×40A BLHeli, 2300 KV, PWM 1000-2000 µs</td></tr>
<tr><td>Batarya</td><td>3S 2200 mAh — izleme YOK (bölücü takılı değil)</td></tr>
<tr><td>RC Alıcı</td><td>Microzone MC6REV2 SBUS → D3 (GPIO44) [SB1], 100000 baud 8E2, UART RX invert, isteğe bağlı 1k seri, besleme kart 5V pini</td></tr>
<tr><td>Kablosuz</td><td>AP "FLY-KONSOL" kanal 1; ESP-NOW beklemede (yer istasyonu yok)</td></tr>
</table></div>
<div class="pn"><h2>Protokol</h2><table>
<tr><th>Alan</th><th>Değer</th></tr>
<tr><td>cmd</td><td>0 MANUAL, 1 TAKEOFF, 2 LAND, 3 ARM, 4 DISARM, 5 KILL, 6 MOTOR_TEST</td></tr>
<tr><td>Eksen</td><td>-1000…1000 (1000 = 22° eğim; yaw 90°/s)</td></tr>
<tr><td>Gaz</td><td>1000…2000 µs (ARM ≤1030)</td></tr>
<tr><td>killSequence</td><td>1-4 normal, ≥5 kilit, 0 kilit aç</td></tr>
<tr><td>Kopma</td><td>Web tazelik 400 ms + FLY failsafe 500 ms</td></tr>
<tr><td>FPV/RC</td><td>SBUS 25 bayt çerçeve; CH1-4 uçuş, CH5 ARM/DISARM, CH6 KALKIŞ/nötr/İNİŞ; stale 500 ms</td></tr>
</table></div>
</div>
</main><script>
"use strict";
const MODES=["DISARM","MANUAL","TAKEOFF","HOVER","LAND","FAILSAFE"];
const FAULTS=["yok","RADIO_TIMEOUT","ATTITUDE","RATE","BATARYA","IMU_READ","GYRO_STUCK","ACCEL_STUCK","LOOP_TIMEOUT","KILL","KALIB"];
let tel=null,lastOk=0,hbOn=true;
const ctrl={thr:1000,roll:0,pitch:0,yaw:0};
const $=id=>document.getElementById(id);
function lg(s){const b=$("lg"),d=document.createElement("div");d.textContent=s;b.appendChild(d);while(b.children.length>200)b.removeChild(b.firstChild);b.scrollTop=b.scrollHeight;}
async function api(q){try{const r=await fetch("/api/cmd?"+q,{cache:"no-store"});return await r.json();}catch(e){return{ok:0};}}
async function poll(){try{const r=await fetch("/api/status",{cache:"no-store"});if(r.ok){tel=await r.json();lastOk=Date.now();render();}}catch(e){}}
let lastCmd=0;
function sendCmd(q){if(tel&&tel.fpv)return Promise.resolve({ok:0});
  const n=Date.now();
  if(n-lastCmd>=50){lastCmd=n;return api(q);}
  setTimeout(()=>{const m=Date.now();if(m-lastCmd>=45){lastCmd=m;api(q);}},50-(n-lastCmd));
  return Promise.resolve({ok:1});}
setInterval(poll,200);poll();
setInterval(()=>{if(!hbOn)return;if(tel&&tel.fpv)return;
  api("cmd=0&roll="+ctrl.roll+"&pitch="+ctrl.pitch+"&yaw="+ctrl.yaw+"&thr="+ctrl.thr+"&ks=1");},100);
let wras=false;
setInterval(()=>{if(tel&&tel.fpv){wras=false;$("wrn").classList.remove("show");return;}
  const st=Date.now()-lastOk>2000;
  $("wrn").classList.toggle("show",st);
  if(st&&!wras){wras=true;neutral();lg("BAĞLANTI YAVAŞ — nötrlendi (akış sürüyor)");}
  if(!st)wras=false;
  if(st)$("bA").disabled=true;},500);
function sc(c,cl){const e=$(c);e.classList.remove("ok","er","wa");if(cl)e.classList.add(cl);}
function render(){if(!tel)return;
  $("vR").textContent=tel.R.toFixed(1);$("vP").textContent=tel.P.toFixed(1);$("vY").textContent=tel.Y.toFixed(1);
  $("vGx").textContent=tel.gx.toFixed(1);$("vT").textContent=tel.thr;
  $("vM").textContent=MODES[tel.mode]||tel.mode;sc("cM",tel.mode===5?"er":(tel.mode===0?"":"ok"));
  $("vA").textContent=tel.arm?"EVET":"hayır";sc("cA",tel.arm?"er":"");
  $("vF").textContent=FAULTS[tel.fault]||tel.fault;sc("cF",tel.fault?"er":"");
  $("vAl").textContent=tel.alt.toFixed(2);$("vV").textContent=tel.vel.toFixed(2);
  $("vC").textContent=tel.cal?"OK":"YOK";sc("cC",tel.cal?"ok":"er");
  $("vVr").textContent=tel.ver?"OK":"DEĞİL";sc("cVr",tel.ver?"ok":"er");
  $("v1").textContent=tel.m[0];$("v2").textContent=tel.m[1];$("v3").textContent=tel.m[2];$("v4").textContent=tel.m[3];
  const bA=$("bArm");bA.textContent="arm="+(tel.arm?1:0);bA.className="bd"+(tel.arm?" on":"");
  const bK=$("bKill");bK.textContent=tel.kill?"KİLİT AÇIK":"KİLİT KAPALI";bK.className="bd"+(tel.kill?" kl":"");
  $("bFw").textContent="FW: "+(tel.fw||"?");
  $("bBat").textContent="bat="+(tel.bat/100).toFixed(2)+"V";
  const bW=$("bWeb");bW.textContent="akis="+(tel.web?"1":"0");bW.className="bd"+(tel.web?" on":"");
  const fp=(tel.fpv===1);
  const bF=$("bFpv");bF.style.display=fp?"":"none";
  $("fpvOn").disabled=fp;$("fpvOff").disabled=!fp;
  /* [K1] FPV sekmesi ARM/DISARM */
  $("fpvArm").disabled=!(fp&&fresh()&&tel.cal===1&&tel.kill===0&&!tel.arm);
  $("fpvDisarm").disabled=!fp;
  if(tel.rcc){const rc=tel.rcc;
    for(let i=1;i<=6;i++){const v=rc[i-1];
      $("vC"+i).textContent=(v==null)?"—":v;
      const pct=(v==null)?0:Math.max(0,Math.min(100,(v-172)/(1811-172)*100));
      $("bC"+i).style.width=pct.toFixed(1)+"%";}}
  $("vRl").textContent=tel.rcl?"OK":"YOK";sc("cRl",tel.rcl?"ok":"er");
  $("vRf").textContent=tel.rfs?"VAR":"yok";sc("cRf",tel.rfs?"er":"");
  $("vFc").textContent=(tel.rfc==null)?"—":tel.rfc;
  $("vM2").textContent=MODES[tel.mode]||tel.mode;sc("cM2",tel.mode===5?"er":(tel.mode===0?"":"ok"));
  $("vA2").textContent=tel.arm?"EVET":"hayır";sc("cA2",tel.arm?"er":"");
  $("vF2").textContent=FAULTS[tel.fault]||tel.fault;sc("cF2",tel.fault?"er":"");
  pre();}
function fresh(){return tel&&(Date.now()-lastOk)<600;}
function pre(){const fpv=tel&&tel.fpv===1;
  const thrOK=fpv?(tel.rcc&&tel.rcc[2]!=null&&tel.rcc[2]<=400):(ctrl.thr<=1030);
  const it=[["Telemetri taze",fresh()],
  ["cal=1",fresh()&&tel.cal===1],
  ["fault≠KALIB",fresh()&&tel.fault!==10],["KİLİT kapalı",tel&&tel.kill===0],
  [fpv?"SBUS Gaz boşta (CH3≤400)":"Gaz ≤1030",thrOK],["Kart düz ≤12°",fresh()&&Math.abs(tel.R)<=12&&Math.abs(tel.P)<=12]];
  if(!fpv)it.splice(1,0,["ver=1 ('g')",fresh()&&tel.ver===1]); /* [K3] FPV'de ver şartı yok */
  const u=$("pc");u.innerHTML="";let ok=true;
  it.forEach(x=>{const li=document.createElement("li");li.textContent=x[1]?"✔ "+x[0]:"✘ "+x[0];
  li.className=x[1]?"pss":"fal";if(!x[1])ok=false;u.appendChild(li);});
  $("bA").disabled=!(ok&&fresh()&&tel&&!tel.arm); /* [K1] FPV kilidi kaldırıldı */
  $("bD").disabled=false;
  $("bU").disabled=!tel.kill;
  document.querySelectorAll(".mt").forEach(b=>b.disabled=!(tel&&!tel.arm&&$("pr").checked&&fresh()));}
function neutral(){ctrl.thr=1000;ctrl.roll=0;ctrl.pitch=0;ctrl.yaw=0;
  $("sT").value=1000;$("sR").value=0;$("sP").value=0;$("sY").value=0;
  $("lT").textContent=1000;$("lR").textContent=0;$("lP").textContent=0;$("lY").textContent=0;}
function bindS(id,l,k){$(id).addEventListener("input",e=>{ctrl[k]=parseInt(e.target.value,10);$(l).textContent=ctrl[k];
  sendCmd("cmd=0&roll="+ctrl.roll+"&pitch="+ctrl.pitch+"&yaw="+ctrl.yaw+"&thr="+ctrl.thr+"&ks=1");});}
bindS("sT","lT","thr");bindS("sR","lR","roll");bindS("sP","lP","pitch");bindS("sY","lY","yaw");
$("bN").addEventListener("click",()=>{neutral();sendCmd("cmd=0&thr=1000&roll=0&pitch=0&yaw=0&ks=1");pre();});
$("bA").addEventListener("click",()=>api("cmd=3&thr="+ctrl.thr));
$("bD").addEventListener("click",()=>api("cmd=4&thr="+ctrl.thr+"&ks=1"));
$("pan").addEventListener("click",()=>{api("cmd=5&thr=1000&ks=6");lg(">>> PANİK/KILL");});
$("bU").addEventListener("click",()=>api("cmd=0&thr=1000&ks=0"));
$("bTo").addEventListener("click",()=>api("cmd=1&thr="+ctrl.thr));
$("bLd").addEventListener("click",()=>api("cmd=2&thr="+ctrl.thr));
$("pr").addEventListener("change",pre);
document.querySelectorAll(".mt").forEach(b=>b.addEventListener("click",()=>{
  if(tel&&tel.arm){alert("Motor testi arm-DURUMUNDA değilken yapılır.");return;}
  if(!confirm("Motor "+b.dataset.m+" ~1.2 sn dönecek. Pervaneler söküklü mü?"))return;
  api("cmd=6&thr="+(1000+parseInt(b.dataset.m,10))+"&ks=1");}));
document.querySelectorAll(".dg").forEach(b=>b.addEventListener("click",()=>{
  api("c="+b.dataset.c);lg(">>> tanı: "+b.dataset.c+" (çıktı USB günlüğünde)");}));
async function fpvToggle(on){try{const r=await fetch("/api/fpv?on="+(on?1:0),{cache:"no-store"});
  const j=await r.json();
  if(j.ok)lg(on?">>> FPV MODU AÇIK — kontrol kumandada (SBUS)":">>> FPV modu kapandı — kontrol web'de");
  else lg(">>> FPV reddedildi: "+(j.err||"?"));
  setTimeout(poll,150);}catch(e){lg(">>> FPV isteği başarısız");}}
$("fpvOn").addEventListener("click",()=>{
  if(tel&&tel.arm){alert("ARM aktifken FPV moduna geçilemez. Önce DISARM.");return;}
  if(!confirm("FPV moduna geçilsin mi?\n\n- Kontrol kumandaya (SBUS) geçer\n- Web slider/heartbeat durur\n- PANİK butonu çalışır (tek istisna)\n- Acil: CH5 aşağı = DISARM"))return;
  fpvToggle(true);});
$("fpvOff").addEventListener("click",()=>fpvToggle(false));
/* [K1] FPV ARM/DISARM — sunucu gerçek SBUS gazını denetler */
$("fpvArm").addEventListener("click",()=>api("cmd=3&thr=1000"));
$("fpvDisarm").addEventListener("click",()=>api("cmd=4&thr=1000&ks=1"));
document.querySelectorAll("nav button").forEach(b=>b.addEventListener("click",()=>{
  document.querySelectorAll("nav button").forEach(x=>x.classList.remove("act"));
  document.querySelectorAll(".tab").forEach(x=>x.classList.remove("act"));
  b.classList.add("act");$(b.dataset.t).classList.add("act");}));
</script></body></html>)HTML";

static void handleRoot() { server.send_P(200, "text/html", INDEX_HTML); }

// [FP6] /api/status'a FPV/RC alanlari eklendi: fpv (mod), rcl (RC link OK),
// rfs (alici FAILSAFE bayragi), rfc (cerceve sayaci), rcc (CH1..CH6 ham).
// Diger alanlar V5.9.16 aynisi.
static void handleStatus() {
  char b[640];
  unsigned bat=(batV>0.5f)?(unsigned)(batV*100.0f):0u;
  snprintf(b,sizeof(b),
    "{\"R\":%.2f,\"P\":%.2f,\"Y\":%.2f,\"gx\":%.2f,\"m\":[%d,%d,%d,%d],\"thr\":%d,"
    "\"arm\":%d,\"mode\":%u,\"fault\":%u,\"bat\":%u,\"alt\":%.2f,\"vel\":%.3f,"
    "\"cal\":%d,\"ver\":%d,\"kill\":%d,\"web\":%d,\"fw\":\"%s\","
    "\"fpv\":%d,\"rcl\":%d,\"rfs\":%d,\"rfc\":%u,"
    "\"rcc\":[%u,%u,%u,%u,%u,%u],\"armwhy\":\"%s\"}",
    roll,pitch,yaw,gx,(int)m1,(int)m2,(int)m3,(int)m4,(int)outThr,
    armed?1:0,(unsigned)mode,(unsigned)lastFault,bat,altEst,velZ,
    calibOk?1:0,gyroScaleVerified?1:0,killLatched?1:0,
    (millis()<webCtlUntil)?1:0, FW_VERSION,
    fpvMode?1:0, sbusRxOK?1:0, sbusFailsafe?1:0, (unsigned)rcFrameCount,
    (unsigned)rcCh[0],(unsigned)rcCh[1],(unsigned)rcCh[2],
    (unsigned)rcCh[3],(unsigned)rcCh[4],(unsigned)rcCh[5],
    armRejectReason);
  server.send(200,"application/json",b);
}

static int webClamp(const String& v,int lo,int hi,int dflt){
  if(!v.length()) return dflt;
  long x=v.toInt(); if(x<lo)x=lo; if(x>hi)x=hi; return (int)x;
}

static void handleCmd() {
  webCtlUntil = millis() + WEBCTL_MS;            // [AP2] tazelik (V5.9.16 aynisi)
  if (server.hasArg("c")) {                      // [AP3] yalniz s/t/i/u
    String c=server.arg("c");
    if (c=="s"||c=="t"||c=="i"||c=="u") { webDiagChar=c[0];
      server.send(200,"application/json","{\"ok\":1}");
    } else server.send(400,"application/json","{\"ok\":0,\"err\":\"g/k yalniz USB uzerinden\"}");
    return;
  }
  int cmd=webClamp(server.arg("cmd"),0,6,0);
  // [FP5] FPV modunda tek kontrol kaynagi SBUS: kontrol komutlari 409.
  // İSTİSNA: KILL (cmd=5) — "KILL=web PANİK butonu (değişmez)" kararı
  // korunur; acil stop her modda calisir. Kilidi Ac (ks=0) FPV'de kapalidir:
  // once FPV'den cikin (ARM'liyken cikis da reddedilir), sonra Kilidi Ac.
  // [K1] FPV'de ARM/DISARM artık web'den kabul edilir (KILL istisnasına
  // eklenen ikinci ve üçüncü istisna). Diğer kontrol komutları 409 [FP5].
  if (fpvMode && cmd != CMD_KILL && cmd != CMD_ARM && cmd != CMD_DISARM) {
    server.send(409,"application/json",
      "{\"ok\":0,\"err\":\"FPV aktif — kontrol kumandada (SBUS); yalniz PANIK/KILL/ARM/DISARM [K1]\"}");
    return;
  }
  // [K6] FPV'de web ARM/DISARM/KILL handleCmd içinde DOĞRUDAN applyRx'e
  // verilir (senkron). seq = lastSeq+1 → delta=+1 → replay koruması MATEMATİKSEL
  // olarak asla reddetmez ([K4] kök nedeni tek noktada çözülür; kuyruk/TTL/
  // SBUS çerçevesi bekleme kalktı). Eksen/gaz alanları güncel SBUS kanal
  // değerleridir; ARM şartları (calibOk, killLatched, escReady, gaz boşta)
  // aynen applyRx'te işler. Red sebebi web cevabında görünür — sessiz red YOK.
  if (fpvMode && (cmd == CMD_ARM || cmd == CMD_DISARM || cmd == CMD_KILL)) {
    if (cmd == CMD_ARM) {
      if (!sbusRxOK) {
        server.send(400,"application/json",
          "{\"ok\":0,\"err\":\"FPV ARM: SBUS linki yok — once kumandayi ac\"}");
        return;
      }
      if (rcThrottle(rcCh[2]) > ARM_MAX_THR) {
        server.send(400,"application/json",
          "{\"ok\":0,\"err\":\"FPV ARM: SBUS gaz bosta degil (CH3'u asagi indir)\"}");
        return;
      }
    }
    ControlPacket wp = {};
    wp.cmd          = (uint8_t)cmd;
    wp.roll         = rcAxis(rcCh[0]);
    wp.pitch        = rcAxis(rcCh[1]);
    wp.throttle     = (int16_t)rcThrottle(rcCh[2]);
    wp.yaw          = rcAxis(rcCh[3]);
    // [K6] DISARM (ks=0) kill latch'i de temizler: FPV içinde 'Kilidi Ac'
    // yolu yoktu; PANİK sonrası bilinçli web DISARM kilidi açar. KILL (ks=6)
    // latch'ler. KILL/PANİK davranışı DEĞİŞMEDİ.
    wp.killSequence = (cmd == CMD_KILL) ? 6 : ((cmd == CMD_DISARM) ? 0 : 1);
    wp.seq          = (uint16_t)(lastSeq + 1);   // delta=+1 → asla replay değil
    if (wp.seq == 0) wp.seq = 1;                 // 0 ASLA [FP3]
    wp.crc          = 0;
    applyRx(millis(), wp);
    char qb[128];
    snprintf(qb,sizeof(qb),
      "{\"ok\":1,\"cmd\":%d,\"armed\":%d,\"why\":\"%s\"}",
      (int)cmd, armed?1:0, armRejectReason);
    server.send(200,"application/json",qb);
    return;
  }
  int thr=webClamp(server.arg("thr"),1000,2000,1000);
  int r  =webClamp(server.arg("roll"),-1000,1000,0);
  int p  =webClamp(server.arg("pitch"),-1000,1000,0);
  int yv =webClamp(server.arg("yaw"),-1000,1000,0);
  int ks =webClamp(server.arg("ks"),0,10,1);
  if (cmd==CMD_ARM && thr>ARM_MAX_THR) {
    server.send(400,"application/json","{\"ok\":0,\"err\":\"ARM icin gaz<=1030\"}");
    return;
  }
  if (cmd==CMD_MANUAL) { webThr=thr; webRoll=r; webPitch=p; webYaw=yv; }
  ControlPacket pkt={};
  pkt.cmd=(uint8_t)cmd; pkt.roll=(int16_t)r; pkt.pitch=(int16_t)p;
  pkt.yaw=(int16_t)yv; pkt.throttle=(int16_t)thr;
  pkt.killSequence=(uint8_t)ks; pkt.seq=webNextSeq(); pkt.crc=0;
  bool ok=applyRx(millis(),pkt);
  char b[64];
  snprintf(b,sizeof(b),"{\"ok\":%d,\"cmd\":%d}",ok?1:0,cmd);
  server.send(200,"application/json",b);
}

// [FP2] FPV mod anahtari (/api/fpv?on=1|0). fpvMode EEPROM'a YAZILMAZ:
// her acilista false. ARM'liyken gecis HER YONE reddedilir (409) —
// ucusta kontrol kaynagi degismez. KILL latch aktifken giris de reddedilir
// (FPV icinde Kilidi Ac yolu yok; kilit web yoluyla ancak FPV disinda acilir).
// Geciste kenar algilayici sifirlanir (prevCh6State=-1 [K2: CH5 kaldirildi],
// rcSeq=1): ilk cerceve komut uretmez → guc acilisi / mod gecisi kazara
// ARM/KALKIS korumasi [FP2]; applyRx yeni RC seq oturumuyla baslar.
static void handleFpv() {
  String onS = server.arg("on");
  bool on = (onS == "1" || onS == "true" || onS == "on");
  char b[96];
  if (on == fpvMode) {                      // istenen durum zaten aktif
    snprintf(b,sizeof(b),"{\"ok\":1,\"fpv\":%d}", fpvMode?1:0);
    server.send(200,"application/json",b);
    return;
  }
  if (armed) {
    server.send(409,"application/json","{\"ok\":0,\"err\":\"ARM aktif — once DISARM\"}");
    return;
  }
  if (on && killLatched) {
    server.send(409,"application/json","{\"ok\":0,\"err\":\"KILL latch aktif — once Kilidi Ac\"}");
    return;
  }
  fpvMode = on;
  if (fpvMode) {
    sbusRxOK = false;                       // taze cerceve gelene kadar besleme yok
    prevCh6State = -1;                      // [FP2] ilk cerceve komut uretmez ([K2]: CH5 kenari kaldirildi)
    rcSeq = 1;                              // [FP2] yeni RC seq oturumu
    Serial.println(F("FPV: mod ACIK — kontrol kaynagi SBUS [FP2][FP5]"));
  } else {
    // [V1] FPV çıkışı: web seq sayacı, RC oturumunun applyRx'e bıraktığı
    // lastSeq'in gerisinde kalmış olabilir (RC seq döngü hızında büyür).
    // Replay koruması web isteklerini (PANİK dahil) bir süre reddederdi;
    // webSeq'i lastSeq'in güvenle önüne taşı (applyRx'e DOKUNULMADI).
    uint16_t ls = lastSeq;
    if (ls >= 1000 && ls <= 64000) {
      if ((int32_t)webSeq - (int32_t)ls <= 16) webSeq = (uint16_t)(ls + 16);
    } else {
      webSeq = 10000;   // uç değerlerde: büyük geri sıçrama → applyRx "yeni oturum" kabul eder
    }
    Serial.println(F("FPV: mod KAPALI — kontrol kaynagi web"));
  }
  snprintf(b,sizeof(b),"{\"ok\":1,\"fpv\":%d}", fpvMode?1:0);
  server.send(200,"application/json",b);
}

// [AP3] bloklamayan tanilama (s/t/i/u); g/k USB'de kalir.
// handleSerial'deki ayni dallanmanin kopyasidir (regresyon riskine karsi
// mevcut handleSerial refactor edilmedi).
static void webDiagRun(char c) {
  switch (c) {
    case 's':
      Serial.printf("R=%.1f P=%.1f Y=%.1f gx=%.1f g0=%.2f scale=%.6f alt=%.2f bat=%.2f mode=%u cal=%d ver=%d\n",
        roll,pitch,yaw,gx,g0,gyroScaleDps,altEst,batV,mode,calibOk?1:0,gyroScaleVerified?1:0);
      Serial.printf("[L1] batarya=%dmAh %dC sinir=%.0fA estI=%.1fA girisSayisi=%u\n",
        BAT_CAPACITY_MAH, BAT_C_RATING, BAT_I_MAX_A, estIA, (unsigned)limCount);
      break;
    case 't': {
      uint32_t avg = loopStats.n ? (uint32_t)(loopStats.sum_us/loopStats.n) : 0;
      uint32_t ackOk, ackFail;
      portENTER_CRITICAL(&txStatMux);
      ackOk = espNowAckOk; ackFail = espNowAckFail;
      espNowAckOk = 0; espNowAckFail = 0;
      portEXIT_CRITICAL(&txStatMux);
      Serial.printf("Loop n=%u avg=%lu max=%lu min=%lu ovr=%u warn=%u txerr=%u ackOk=%u ackFail=%u nan=%u\n",
        loopStats.n, avg, loopStats.max_us, loopStats.min_us, loopStats.overruns, loopStats.warns,
        (unsigned)espNowTxErr, (unsigned)ackOk, (unsigned)ackFail, (unsigned)imuNanTotal);
      loopStats = LoopStats{}; espNowTxErr = 0; imuNanTotal = 0;
      break; }
    case 'i': diagRawImu(); break;
    case 'u': diagUnitCheck(); break;
  }
}

static void webApiSetup() {
  server.on("/", handleRoot);
  server.on("/api/status", handleStatus);
  server.on("/api/cmd", handleCmd);
  server.on("/api/fpv", handleFpv);          // [FP2]
  server.begin();
  Serial.println(F("Web: http://192.168.4.1  (PC-KONSOL V1.3.0, AP: FLY-KONSOL)"));
}

// ============ SERIAL ============
static void handleSerial() {
  int n=0;
  while (Serial.available() && n<32) {
    char c=Serial.read(); n++;
    // [W2] 'W' satir modu: CSV satiri toplanir, '\n' ile uygulanir
    // ([FP5] FPV modunda webCmdLine içinde reddedilir)
    if (webActive) {
      if (c=='\n' || c=='\r') {
        if (webLen>0) { webLine[webLen]='\0'; webCmdLine(webLine); }
        webActive=false; webLen=0;
      } else if (webLen < WEB_LINE_MAX-1) {
        webLine[webLen++]=c;
      } else {
        webActive=false; webLen=0;
        Serial.println(F("W: satir tasmasi, satir atildi"));
      }
    }
    else if (c=='W') { webActive=true; webLen=0; }
    else if (!armed && c>='1' && c<='4') {
      Serial.println(F("MOTOR TEST — PERVANELERI SOK"));
      motorTestId=c-'0'; motorTestUntil=millis()+1200;
    }
    else if (c=='s'||c=='S') {
      Serial.printf("R=%.1f P=%.1f Y=%.1f gx=%.1f g0=%.2f scale=%.6f alt=%.2f bat=%.2f mode=%u cal=%d ver=%d\n",
        roll,pitch,yaw,gx,g0,gyroScaleDps,altEst,batV,mode,calibOk?1:0,gyroScaleVerified?1:0);
      Serial.printf("[L1] batarya=%dmAh %dC sinir=%.0fA estI=%.1fA girisSayisi=%u\n",
        BAT_CAPACITY_MAH, BAT_C_RATING, BAT_I_MAX_A, estIA, (unsigned)limCount);
    }
    else if (c=='m'||c=='M') Serial.printf("MIX %d %d %d\n",MIX_ROLL,MIX_PITCH,MIX_YAW);
    else if (c=='r'||c=='R') {
      // [FP7] SBUS kanal izleme — DISARM'da da, FPV modu KAPALIyken de
      // calisir (loop, fpvMode=false iken sbusReadFrame() ile sadece
      // PARSE eder, applyRx BESLEMEZ [FP5]). Kablolama/yön doğrulaması
      // pervanesiz burada yapılır (DONANIMDA DOĞRULANMALI).
      Serial.printf("RC: ch1=%u ch2=%u ch3=%u ch4=%u ch5=%u ch6=%u ch7=%u ch8=%u\n",
        (unsigned)rcCh[0],(unsigned)rcCh[1],(unsigned)rcCh[2],(unsigned)rcCh[3],
        (unsigned)rcCh[4],(unsigned)rcCh[5],(unsigned)rcCh[6],(unsigned)rcCh[7]);
      Serial.printf("RC: FAILSAFE=%d LOST=%d frames=%u ok=%d\n",
        sbusFailsafe?1:0, sbusFrmLost?1:0, (unsigned)rcFrameCount, sbusRxOK?1:0);
    }
    else if (c=='k'||c=='K') run6PosCalibration();
    else if (c=='b'||c=='B') calibrateBattery();
    else if (c=='g'||c=='G') verifyGyroScaleBothAxes();
    else if (c=='x'||c=='X') { auto r = verifyOneAxisImpl('x'); Serial.printf("X: %s\n", r.ok?"PASS":r.reason); }
    else if (c=='y'||c=='Y') { auto r = verifyOneAxisImpl('y'); Serial.printf("Y: %s\n", r.ok?"PASS":r.reason); }
    else if (c=='i'||c=='I') diagRawImu();
    else if (c=='u'||c=='U') diagUnitCheck();
    else if (c=='c'||c=='C') clearCalibEEPROM();
    else if (c=='t'||c=='T') {
      uint32_t avg = loopStats.n ? (uint32_t)(loopStats.sum_us/loopStats.n) : 0;
      // [G2] ack sayaçları callback ile paylaşılıyor — kritik bölümde oku+resetle
      uint32_t ackOk, ackFail;
      portENTER_CRITICAL(&txStatMux);
      ackOk = espNowAckOk; ackFail = espNowAckFail;
      espNowAckOk = 0; espNowAckFail = 0;
      portEXIT_CRITICAL(&txStatMux);
      Serial.printf("Loop n=%u avg=%lu max=%lu min=%lu ovr=%u warn=%u txerr=%u ackOk=%u ackFail=%u nan=%u\n",
        loopStats.n, avg, loopStats.max_us, loopStats.min_us, loopStats.overruns, loopStats.warns,
        (unsigned)espNowTxErr, (unsigned)ackOk, (unsigned)ackFail, (unsigned)imuNanTotal);
      loopStats = LoopStats{};
      espNowTxErr = 0;
      imuNanTotal = 0;
    }
  }
}

// ═════════════════ SETUP ═════════════════
void setup() {
  Serial.begin(115200); delay(200);
  ledSet(0,0,40);

  pwmAttach(PIN_M1); pwmAttach(PIN_M2); pwmAttach(PIN_M3); pwmAttach(PIN_M4);
  motorsMin();

  // [H1] Resmi kütüphane API'si (v1.0.2 kaynağından doğrulandı):
  //   status_t begin(uint8_t address, SensorSettings *p = NULL);
  //   başarı = IMU_SUCCESS (0) → doğru kontrol `!= IMU_SUCCESS`.
  //   Eski `if (!imu.begin())` adres parametresi olmadan derlenmez;
  //   adres verilse bile polarite tersti (başarıda "IMU yok" yazacaktı).
  status_t imuSt = imu.begin(IMU_ADDR_A);
  if (imuSt != IMU_SUCCESS) {
    Serial.printf("IMU 0x%02X yanit vermedi (err=%d), 0x%02X deneniyor\n",
                  IMU_ADDR_A, (int)imuSt, IMU_ADDR_B);
    imuSt = imu.begin(IMU_ADDR_B);
  }
  if (imuSt != IMU_SUCCESS) {
    Serial.printf("IMU yok (0x%02X ve 0x%02X denendi, err=%d)\n",
                  IMU_ADDR_A, IMU_ADDR_B, (int)imuSt);
    while (true) { motorsMin(); ledSet(90,0,0); delay(120); ledSet(0,0,0); delay(120); }
  }

#if IMU_MOUNT_Z_DOWN
  // [L1] akım bütçesi bilgilendirmesi
  Serial.printf("[L1] Batarya akim sinirlayici AKTIF: %dmAh x %dC = %.0fA tavan (motor tahmini %.0fA)\n",
                BAT_CAPACITY_MAH, BAT_C_RATING, BAT_I_MAX_A, MOTOR_I_FULL_A);
  // [SB2] Aktif montaj dönüşümü bilgilendirmesi (teşhis karışıklığını önler:
  // 'i' HAM değer basar — aZ düz kartta -1g GÖRÜNÜR; dönüşmüş değerler
  // m=/TEL satırlarındadır).
  Serial.println(F("[SB2] IMU montaj donusumu AKTIF: cip-asagi + 90 derece yaw (burun-yukari i -> ham aY NEGATIF olmali; m= satirinda P>0 olmali)"));
#endif

  if (!loadCalibFromEEPROM()) {
    Serial.println(F("Yeni kalib — hizli kalibrasyon"));
    // [S3] Isınma gecikmesi: gyro açılış geçişinde (ısınma) kayda değer
    // sapma gösterebilir; hemen ölçülen bias kalıcı olarak bozuk yazılır.
    // 3 sn bekleme + [S2] ile birlikte açılış bias hatasına çift savunma.
    Serial.println(F("Gyro isinma bekleniyor (3 sn)"));
    ledSet(0, 0, 60);
    delay(3000);
    calibrateImu();
  } else {
    Serial.println(F("Kalib EEPROM'dan yuklendi"));
  }

  if (calibOk && !gyroScaleVerified) {
    Serial.println(F(">>> 'g' ile gyro testi ZORUNLU. ARM reddedilecek."));
  }

  if (BAT_ADC_PIN >= 0) analogReadResolution(12);
  batteryOk = batteryDividerLooksValid();
  if (batteryOk) Serial.println(F("Batarya AKTIF"));
  else           Serial.println(F("Batarya KAPALI"));

#ifdef USE_BAROMETER
  Wire.begin(BARO_SDA, BARO_SCL);
  baroOk = baro.begin(0x76) || baro.begin(0x77);
  if (baroOk) Serial.println(F("Baro OK"));
  else        Serial.println(F("Baro YOK"));
#endif

  // [FP1] SBUS girişi: D3 (GPIO44) [SB1], 100000 baud, 8E2 (even parity, 2 stop),
  // RX invert (MC6REV2 SBUS idle-high sinyali için donanımsal seviye
  // çevirme — 1k/2k bölücü gerilim sınırını indirir, invert UART'ta).
  // TX yok (-1). 256 bayt RX ring buffer (~10 çerçeve @ 100000 baud 8E2).
  Serial1.setRxBufferSize(256);
  Serial1.begin(RC_SBUS_BAUD, SERIAL_8E2, RC_SBUS_PIN, -1, true);
  Serial.println(F("RC: SBUS D3 (GPIO44) 100000 8E2 RX-invert hazir [FP1] [SB1]"));

  escArmSequence();

  WiFi.mode(WIFI_AP_STA); WiFi.disconnect();   // [AP1] AP+STA

  // [K5] Kanal ayarı dönüş kontrolü
  esp_err_t err = esp_wifi_set_channel(RADIO_CH, WIFI_SECOND_CHAN_NONE);
  if (err != ESP_OK) {
    Serial.printf("HATA set_channel(%u): %d\n", RADIO_CH, err);
    while (true) { ledSet(90,0,0); delay(200); ledSet(0,0,0); delay(200); }
  }

  // [AP1] PC-KONSOL kablosuz arayuz: AP kanali RADIO_CH ile ayni
  if (!WiFi.softAP("FLY-KONSOL", "12345678", RADIO_CH)) {
    Serial.println(F("HATA softAP - web arayuz yok, USB yolundan devam"));
  } else {
    Serial.print(F("WiFi AP: FLY-KONSOL  IP: "));
    Serial.println(WiFi.softAPIP().toString().c_str());
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println(F("ESP-NOW init HATA"));
    while (true) { ledSet(90,0,40); delay(200); ledSet(0,0,0); delay(200); }
  }

#ifdef USE_ENCRYPTED_ESPNOW
  // [G5] IDF kaynağı: esp_now_set_pmk() ESP-NOW başlatılmadan çağrılırsa
  // ESP_ERR_ESPNOW_NOT_INIT döndürür → init'ten SONRA çağrılmalı.
  err = esp_now_set_pmk(PMK);
  if (err != ESP_OK) {
    Serial.printf("HATA set_pmk: %d\n", err);
    while (true) { ledSet(90,0,0); delay(200); ledSet(0,0,0); delay(200); }
  }
#endif

  err = esp_now_register_recv_cb(onRecv);
  if (err != ESP_OK) {
    Serial.printf("HATA recv_cb: %d\n", err);
    while (true) { ledSet(90,0,0); delay(200); ledSet(0,0,0); delay(200); }
  }
  err = esp_now_register_send_cb(onSent);
  if (err != ESP_OK) {
    Serial.printf("HATA send_cb: %d\n", err);
    while (true) { ledSet(90,0,0); delay(200); ledSet(0,0,0); delay(200); }
  }

  esp_now_peer_info_t peer={};
  memcpy(peer.peer_addr, groundMac, 6);
  peer.channel=RADIO_CH;
#ifdef USE_ENCRYPTED_ESPNOW
  peer.encrypt = true;
  memcpy(peer.lmk, LMK, 16);
#else
  peer.encrypt = false;
#endif
  err = esp_now_add_peer(&peer);
  if (err != ESP_OK) {
    Serial.printf("HATA add_peer: %d — groundMac kontrol!\n", err);
    while (true) { ledSet(90,0,0); delay(400); ledSet(0,0,0); delay(200); }
  }

  lastRxMs=millis(); lastUs=micros(); lastGoodControl=millis();

  webApiSetup();
  Serial.printf("\n=== %s init tamamlandi ===\n", FW_VERSION);
  Serial.println(F("ESP-NOW hazir, peer eklendi, callback aktif"));
  Serial.println(F("Komutlar: 1-4|s|k|b|g|x|y|i|u|c|t|r|W"));
  Serial.println(F("PC-KONSOL: 'W cmd,roll,pitch,yaw,thr,kill,seq' satiri aktif"));
  Serial.println(F("Ilk kullanim: 'i' → 'u' → 'g'"));
  Serial.println(F("ARM oncesi 'g' ZORUNLU (yalniz NORMAL mod; FPV'de serbest [K3])"));
  Serial.println(F("FPV: 'r' ile SBUS kanal izle; mod gecisi web FPV sekmesinde"));
  Serial.println(F("FPV ARM/DISARM web'den dogrudan uygulanir [K1][K6]; egim serbest [K5]; gyro testi serbest [K3]"));
}

// ═════════════════ LOOP ═════════════════
void loop() {
  unsigned long now=millis();
  unsigned long nowUs=micros();
  uint32_t dt_us=nowUs-lastUs;
  float dtRaw=dt_us*1e-6f;
  lastUs=nowUs;
  updateLoopStats(dt_us);

  skipControl = (dtRaw>DT_MAX || dtRaw<0.0004f);
  float dt = skipControl ? 0.004f : dtRaw;

  handleSerial();
  server.handleClient();                          // [AP1]
  if (webDiagChar) { char c=webDiagChar; webDiagChar=0; webDiagRun(c); }

  // [FP3][FP5] Kontrol kaynağı seçimi:
  //  - fpvMode: TEK kaynak SBUS → rcFeed(now); web self-stream DURUR,
  //    heartbeat istemcide zaten kesilmiştir [FP5][FP6].
  //  - normal: web self-stream (V5.9.16 aynısı); ayrıca SBUS yalnızca
  //    PARSE edilir ki 'r' telemetrisi ve FPV sekmesi fpv kapalıyken de
  //    canlı olsun — applyRx BESLENMEZ (kontrol etkisi sıfır) [FP5][FP7].
  static bool webGapLogged=false;
  static uint32_t webGapCount=0;
  if (fpvMode) {
    rcFeed(now);                                  // [FP3]
  } else {
    sbusReadFrame();                              // [FP7] yalnız parse
    // [AP2][AP7][AP8] Web kontrol self-stream (50 Hz, tazelik penceresi icinde)
    if (now>=webCtlUntil && webCtlT && armed) {
      if (!webGapLogged) {
        webGapLogged=true; webGapCount++;
        Serial.printf("WEB: kontrol akisi kesildi #%u (son web komutundan beri %lu ms)\n",
                      (unsigned)webGapCount, (unsigned long)(now-(webCtlUntil-WEBCTL_MS)));
      }
    }
    if (now<webCtlUntil) webGapLogged=false;
    if (now-webCtlT>=20 && now<webCtlUntil) {
      webCtlT=now;
      ControlPacket wp={};
      wp.cmd=CMD_MANUAL;
      wp.roll=(int16_t)webRoll; wp.pitch=(int16_t)webPitch;
      wp.yaw=(int16_t)webYaw;  wp.throttle=(int16_t)webThr;
      wp.killSequence = killLatched?6:1;
      wp.seq = webNextSeq();
      applyRx(now,wp);
    }
  }

  // [G1] Bias güncellemesi yalnızca IMU okuması GEÇERLİyse çalışır
  if (!skipControl) { if (readImu(dt)) onlineGyroBias(); }
  readBattery();
  if (!skipControl) checkAttitudeFailsafe(now);

  // [T1] İmzalı delta: lastRxMs, handleCmd içindeki taze millis() ile
  // yazılabildiğinden döngü başındaki now'dan birkaç ms İLERİDE olabilir.
  // İşaretsiz çıkarma sardığı için ARM ile aynı turda sahte failsafe
  // tetikleniyordu (donanım kanıtı: 4294967292 ms = -4 ms). Negatif
  // delta = bağlantı TAZE demektir; yalnızca gerçek >500 ms gecikmede
  // failsafe tetiklenir.
  long rxMs = (long)(now - lastRxMs);
  if (armed && !failsafe && rxMs > (long)RC_TIMEOUT_MS) {
    // [AP8] Teshis: failsafe aninda akis durumunu raporla
    // [FP5] kaynak bilgisi eklendi: FPV'de SBUS beslemesi, normalde web akışı
    Serial.printf("TESHIS: son gecerli komut %ld ms once (web penceresi: %s, kaynak: %s)\n",
                  rxMs, (now<webCtlUntil)?"acik":"KAPALI",
                  fpvMode?"SBUS/FPV":"web/ESP-NOW");
    enterFailsafe("FAILSAFE: radyo timeout",FAULT_RADIO_TIMEOUT);
  }

  if (rxNew) {
    ControlPacket local;
    portENTER_CRITICAL(&rxMux);
    local=rxBuf[rxWrite]; rxNew=false;
    portEXIT_CRITICAL(&rxMux);
    // [FP5] FPV modunda ESP-NOW paketleri DOKULUR ama UYGULANMAZ
    // (tek kontrol kaynağı SBUS; tampon şişmesi ve FPV çıkışında eski
    // paketin anında uygulanması engellenir).
    if (!fpvMode) applyRx(now,local);
  }

  if (!skipControl) {
    lastGoodControl=now;
    autoProfile(now);
    control(dt);
    writeAllMotors();
  } else if (armed && (now-lastGoodControl>300)) {
    motorsMin(); armed=false; failsafe=false; mode=MODE_DISARM;
    Serial.println(F("FAILSAFE: dongu tikanik"));
    lastFault = FAULT_LOOP_TIMEOUT;
  }

  if (failsafe && (now-lastFailLog>500)) {
    lastFailLog=now;
    Serial.printf("FAILSAFE aktif: fault=%u\n",(uint8_t)lastFault);
  }
  ledStatus(now);

  static unsigned long telT=0, logT=0;
  if (now-telT>=40) { telT=now; sendTel(); }
  if (now-logT>=250) {
    logT=now;
    Serial.printf("m=%u arm=%d R=%.1f P=%.1f gx=%.1f thr=%d alt=%.2f vel=%.2f Iest=%.0fA lim=%d\n",
      mode, armed?1:0, roll, pitch, gx, outThr, altEst, velZ, estIA, limPrev?1:0);
  }

  // [W1] PC-KONSOL JSON telemetrisi (10 Hz). Tek satir, \n ile biter;
  // {"TEL": ile basladigi icin insan-okur satirlardan ayirt edilir.
  static unsigned long jsonT=0;
  if (now-jsonT>=100) {
    jsonT=now;
    Serial.printf("{\"TEL\":1,\"t\":%lu,\"R\":%.2f,\"P\":%.2f,\"Y\":%.2f,\"gx\":%.2f,"
                  "\"m\":[%d,%d,%d,%d],\"thr\":%d,\"arm\":%d,\"mode\":%u,\"fault\":%u,"
                  "\"bat\":%u,\"alt\":%.2f,\"vel\":%.3f,\"seq\":%u,\"cal\":%d,\"ver\":%d,\"ovr\":%u}\n",
      (unsigned long)now, roll, pitch, yaw, gx,
      (int)m1,(int)m2,(int)m3,(int)m4, (int)outThr,
      armed?1:0, (unsigned)mode, (unsigned)lastFault,
      (unsigned)((batV>0.5f)?(uint16_t)(batV*100.0f):0), altEst, velZ,
      (unsigned)lastSeq, calibOk?1:0, gyroScaleVerified?1:0,
      (unsigned)loopStats.overruns);
  }
}
