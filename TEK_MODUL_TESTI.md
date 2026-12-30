# Tek modül testi

Bu branch (`tek-modul-test`) yalnızca **bir** modülü çalıştırır. Diğer üçünün takılı olması gerekmez. Dört modüllü sürüş `main` branch'inde.

Modül, tam robotla aynı `src/main/deploy/swerve/` dosyalarından kurulur. Burada bulduğun offset, yön ve P değerleri tam robotta da geçerlidir.

## Hazırlık

1. **Hangi modül?** `Constants.java` içindeki `ModuleTestConstants.MODULE`. Şu an `frontleft`.

   | Modül | Kraken | SPARK MAX | CANcoder |
   |---|---|---|---|
   | `frontleft` | 1 | 2 | 9 |
   | `frontright` | 3 | 4 | 10 |
   | `backleft` | 5 | 6 | 11 |
   | `backright` | 7 | 8 | 12 |

2. **CAN:** roboRIO → Kraken → SPARK MAX → CANcoder → PDH. PDH'nin sonlandırması açık olsun.
3. **Dişli oranı:** `modules/physicalproperties.json`, şu an R2 (6.03).
4. Modülü sağlamca sabitle, **teker havada** olsun. El, saç ve kabloları uzak tut. Enter tuşu robotu disable eder, Space acil durdurur.

## Kontroller (Teleop, Xbox kolu)

| Tuş | İş |
|---|---|
| D-pad sol / sağ (basılı) | Yönlendirme motoruna +1.5 V / -1.5 V, PID yok |
| D-pad yukarı / aşağı (basılı) | Sürüş motoruna +1.5 V / -1.5 V, PID yok |
| Y / X / A / B (basılı) | Teker 0° / 90° / 180° / -90° açısına gider |
| Sol çubuk | Teker çubuğun yönüne döner ve itildiği kadar hızlanır (en çok 1.5 m/s) |

Açılar: 0° robotun önü, yukarıdan bakınca saat yönünün tersi artı.

## Test sırası

Bütün değerler Elastic veya AdvantageScope'ta `SmartDashboard/Tek Modul/` altında. **Sırayı atlama:** yön yanlışken PID'li tuşlara basarsan teker durmadan döner.

### 1. Bağlantı (disable)
`Bagli/Kraken`, `Bagli/SPARK MAX` ve `Bagli/CANcoder` üçü de `true` olmalı. Değilse o cihazın CAN kablosuna, gücüne ve ID'sine bak.

### 2. CANcoder yönü (disable)
Tekeri yukarıdan bakarak elle saat yönünün **tersine** çevir. `Offset` **artmalı**. Azalıyorsa modülün JSON dosyasında `absoluteEncoderInverted: true` yap, yeniden yükle.

### 3. Yönlendirme motorunun yönü (enable)
D-pad **sola** basılı tut. Teker en az 30° dönünce `Yon Testi` sonucu yazar:

| Sonuç | Yapılacak |
|---|---|
| `DOGRU` | Devam et |
| `TERS` | `inverted.angle` değerini ters çevir, yeniden yükle, tekrar dene |
| `HATA: ... CANcoder degismiyor` | CANcoder mıknatısı veya ID'si yanlış |
| `HATA: ... disli orani tutmuyor` | `angle.gearRatio` 26 mı, kontrol et |

`Olculuyor` yazısı değişmiyorsa motor dönmüyordur.

### 4. Offset (disable)
Tekeri düz ileri hizala. Okunan `Offset` değerini modülün `absoluteEncoderOffset` alanına yaz, yeniden yükle. `Aci Gercek` 0'a yakın olmalı.

### 5. Sürüş yönü (enable)
D-pad **yukarı**. Teker robotu **ileri** götürecek yönde dönmeli. Tersse önce 4. adımdaki hizanın 180° ters olmadığına bak, sonra `inverted.drive` değerini ters çevir.

### 6. Yönlendirme P ayarı (enable)
Y ve X tuşlarına sırayla bas, `Aci Hedef` ile `Aci Gercek` grafiğine bak. `Ayar/Yonlendirme P` değerini canlı değiştir:
- Yavaş kalıyor veya hedefe varmıyorsa artır.
- Hedefi geçip geri geliyor veya titriyorsa azalt. Gerekirse çok küçük `Yonlendirme D` ekle.

Başlangıç 3.3. YAGSL sitesindeki 40'ı **yazma**, birimi farklı.

### 7. Hepsi birlikte
Sol çubuğu farklı yönlere it. Teker 180° dönmek yerine kısa yoldan gidip geriye dönebilir, bu normaldir.

**Canlı değerler kaydedilmez.** Beğendiklerini `modules/pidfproperties.json` dosyasına yaz.

> Sürüş için SysId ve `Surus P` ayarını burada kesinleştirme. Teker havadayken robotun ağırlığı yoktur, sonuç gerçek robota uymaz. Onu dört modül takılınca `main` branch'inde yap.
