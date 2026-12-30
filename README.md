# 10141 sezon öncesi swerve (roboRIO 2.0)

> **Bu branch tek modül testi içindir.** Rehber: [TEK_MODUL_TESTI.md](TEK_MODUL_TESTI.md). Aşağısı dört modüllü robotu (`main`) anlatır.

MK5i **R2 (6.03:1)**, Kraken X60 sürüş, SPARK MAX + NEO 2.0 yönlendirme, CANcoder, gyro yok.

| Kütüphane | Sürüm | Not |
|---|---|---|
| WPILib | 2026.2.1 | roboRIO destekleyen son sürüm |
| YAGSL | 2026.10.03 | roboRIO destekleyen son sürüm, 2026.10.08 ve sonrası SystemCore |
| YAMS | 2026.9.16 | **Güncelleme.** 2026.10.13 bu YAGSL ile gerçek robotta gyro okurken çöker |

`vendordeps/yagsl-2026.10.03.json` içindeki Studica kimliği elle düzeltildi. YAGSL'yi internetten yeniden kurarsan derleme bozulur.

## 1. Kendi robotuna göre doldur

`src/main/deploy/swerve/` altında:

| Dosya | Alan | Şu anki değer |
|---|---|---|
| `modules/*.json` | `drive.id` / `angle.id` / `absoluteEncoder.id` | Sol ön 1/2/9, sağ ön 3/4/10, sol arka 5/6/11, sağ arka 7/8/12 |
| `modules/*.json` | `location` (inç, robot merkezinden teker merkezine) | 10.875, **ölçüp değiştir** |
| `modules/*.json` | `absoluteEncoderOffset` | 0, 2. adımda ölçülecek |
| `modules/physicalproperties.json` | `drive.gearRatio` | 6.03 (R1 = 7.03, R2 = 6.03, R3 = 5.27) |
| `modules/physicalproperties.json` | `drive.diameter` | 4 inç, aşınmış tekeri ölç |

## 2. İlk çalıştırma (robot takozda, tekerler havada)

1. Phoenix Tuner X ve REV Hardware Client ile firmware'leri güncelle, CAN ID'leri ver.
2. Kodu yükle, robot **disable** kalsın. SmartDashboard/Elastic'te `Swerve Offset/...` değerlerini aç.
3. Her modülü yukarıdan bakarak elle saat yönünün tersine çevir. Değer **artmalı**. Azalıyorsa `absoluteEncoderInverted: true`.
4. Dört tekeri de düz ileri hizala, bevel dişlilerin hepsi aynı tarafa baksın. Okunan dereceleri `absoluteEncoderOffset` alanlarına yaz, yeniden yükle.
5. Enable et, sol çubuğu hafif ileri it:
   - Teker durmadan dönüyor ya da titriyorsa `inverted.angle` değerini ters çevir.
   - Teker geriye dönüyorsa önce 4. adımdaki hizayı kontrol et, sonra `inverted.drive` değerini ters çevir.
6. Sağ çubuğu sola it. Robot yukarıdan bakınca saat yönünün tersine dönmeli. Dönmüyorsa modül konumları veya CAN ID'ler karışmıştır.

## 3. Kontroller

| Tuş | İş |
|---|---|
| Sol çubuk | İleri/geri ve yana, **robota göre** |
| Sağ çubuk X | Dönüş |
| RB (basılı) | Yavaş mod, %30 |
| X (basılı) | Tekerleri X yapıp kilitle |

## 4. Tuning

Sıra: önce yönlendirme, sonra sürüş. config.yagsl.com'daki **Auto** düğmesi bu sürümle çalışmaz (yalnızca 2027 YAGSL). Sürüş için aynı işi aşağıdaki SysId yapıyor.

### 4a. Yönlendirme (NEO 2.0), canlı, takozda

1. Driver Station'da **Test** modunu seç ve enable et.
2. AdvantageScope'ta ayar modunu aç (arama kutusunun yanındaki düğme) ya da Elastic kullan.
3. `SmartDashboard/Mechanisms/swerve/tuning` komutunu başlat (`running` = true).
4. `Tuning/swerve/modules/azimuth/enabled` = true yap, `azimuth/angle` değerini 0 ile 45 (derece) arasında değiştir.
5. `azimuth/feedback/p` değerini 3.3'ten başlat. Teker yavaş kalıyorsa artır, hedefi aşıp geri geliyorsa azalt. Gerekirse çok küçük `d` ekle, `i` 0 kalsın.
6. Grafik: `Mechanisms/swerve/modules/frontleft/azimuth/mechanism/position`. Birimi **tur**: 45 derece = 0.125.

> YAGSL dokümanındaki SPARK MAX için `p = 40` değerini **kullanma**. O değer volt cinsindendir, bu sürümde SPARK MAX P'si duty cycle/tur cinsinden (40 / 12 = 3.3).

### 4b. Sürüş (Kraken), SysId, yerde, en az 6-8 m boş alan

Test modunda, tuş **basılı** kaldığı sürece çalışır. Bırakınca durur, robot duvara yaklaşırsa bırak.

| Tuş | Test |
|---|---|
| Start + Y | Yavaş ileri (quasistatic) |
| Start + X | Yavaş geri |
| Back + Y | Hızlı ileri (dynamic) |
| Back + X | Hızlı geri |

1. Dört testi tek enable içinde yap.
2. `.wpilog` dosyasını roboRIO'dan indir (`/home/lvuser/logs`, USB takılıysa `/u/logs`).
3. WPILib **SysId** aracında aç, birimi **Rotations** seç.
4. Çıkan kS, kV, kA değerlerini `pidfproperties.json` içinde `drive.s`, `drive.v`, `drive.a` alanlarına yaz.

`drive.v` 0 iken YAGSL kV'yi motor hızı ve dişli oranından kendisi hesaplar, yani SysId yapmadan da sürebilirsin.

### 4c. Sürüş P, canlı

4a'daki gibi, ama `modules/drive/enabled` = true ve `drive/velocity` 0 ile 1 m/s arasında. `drive/feedback/p` 1'den başlar. Hız titreyene kadar artır, sonra biraz düşür.

**Canlı değerler kaydedilmez.** Beğendiklerini `pidfproperties.json` dosyasına yazıp yeniden yükle.

## Gyro eklenince

Kod gyrosuz olduğu için robota göre sürer. Sahaya göre sürüş, otonom ve konum takibi gyro ister.

## Simülasyon testleri

```bash
./gradlew test
```
