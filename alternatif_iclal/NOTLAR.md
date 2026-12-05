# Alternatif: iclal'in zinciri üzerine hızlandırılmış sürümler (iclalversion1–7)

Yarışmada kullanılan sürüm **bu klasördeki dosyalar DEĞİL**, ana paketteki
`cube_pusher.py` (`ros2 launch competition_bringup competition_task.launch.py`).

Bu klasör, takım arkadaşımız iclal'in `competition_bringup` paketindeki
V3…V16 zinciri üzerine 5 Aralık 2026'da yapılan denemeleri saklar. Dosyalar
çalışmak için iclal'in paketine (cube_pusher_chatgpt_v8…v16,
cube_pusher_competition_final_v3…v6) ihtiyaç duyar; onun paketindeki
`scripts/` ve `launch/` klasörlerine kopyalanıp derlenerek çalıştırılır.

## Sonuçlar (Gazebo Fortress, simülasyon süresi, son teslim anı)

| Sürüm | Değişiklik | Sonuç |
|---|---|---|
| **Ana sürüm (cube_pusher.py)** | – | **3/3, 262–283 s (tekrarlı)** |
| iclalversion (orijinal) | – | 1/3, kırmızıda görev durdu |
| iclalversion1 | başarısız küp atlanır, görev durmaz | 1/3 |
| iclalversion2 | B duvarı dönüşü, köşe eşikleri, mavi 3 yerel yanaşma, teslim edilmiş küp kamera filtresi | 3/3, 226,4 s (1 koşu) |
| iclalversion3b | kırmızı 2. parça 10 cm doğuda biter, itiş 0,22 m/s | 3/3, 213,2 s |
| iclalversion4 | uzak küp kamera filtresi, kör itiş 0,15 m/s, köşe dönüşü 0,45 rad/s | 3/3, 191,3 s (1 koşu) |
| iclalversion5 | itiş 0,26 m/s, Nav2 0,75 m/s | kırmızı köşe hizası kaçtı, robot köşede kilitlendi → bırakıldı |
| iclalversion6 / 6b | köşe toleransı 5 cm + yeniden yanaşma, tam konuma oturma | 2/3, 2/3 (mavi köşe) |
| iclalversion6c | köşe yedeğinde 0,60 m lead | 3/3 205,4 s; sonraki koşu yarıda kesildi; 19:46 koşusu 1/3 (teslim edilmiş yeşili kamera 23 cm yanlış ölçtü → kırmızı durdu, sahada kalan kırmızı maviyi de engelledi) |
| **iclalversion7** | teslim edilmiş küplerin kamera tespitleri yok sayılır (kayıtlı merkez + LiDAR korur); uzun süreli takılmada bir kez yeniden yanaşma | **3/3, 204,4 s (1 koşu, hiç kurtarma adımı gerekmedi)** |

## Öğrenilenler

- Bu zincirde mavi küp köşesi (−1.6, −1.2) belirleyici zayıf nokta: köşe
  planlayıcısının tahmini boşluğu koşudan koşuya −40 … +19 mm arasında
  değişiyor (Nav2'nin 10 cm hedef toleransı ve AMCL gürültüsü). Darboğaz
  duvar değil, küpün 0,5 m arkasında yapılan dönüşte bıçak köşesinin küpe
  yaklaşması.
- Video incelemesi: süre kaybının büyük kısmı itişlerde değil, rota
  parçaları arasındaki "0,35 m geri çekil – olduğu yerde dön – yeniden
  yanaş" adımlarında (kırmızı başına ~30 s simülasyon).
- Hızlı zincirde atlanan küp sahada kalıp sıradaki küpün yolunu kapatabiliyor; bu yüzden tek bir hata çoğu zaman iki küp kaybı demek.
- 204 s'lik koşunun dağılımı: itme %42, Nav2 %14, olduğu yerde dönme %13, geri çekilme %9, yanaşma %9, kamera kontrolü %7. Komutlar hiçbir anda 0,8 m/s / 1,5 rad/s sınırını aşmadı (en yüksek 0,64 m/s, 1,18 rad/s).
- Sıralama önce teslim edilen küp sayısına baktığı için, %50'ye varan 2/3
  riski taşıyan ~190–205 s'lik sürüm yerine sürekli 3/3 yapan ana sürüm
  seçildi.
- Bu denemelerde kod üretimi için yapay zekâ (Claude) kullanıldı; tüm
  dosyalarda değişikliklerin gerekçesi başlık açıklamalarında yazılı.
