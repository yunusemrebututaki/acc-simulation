# Uyarlamali Hiz Sabitleme (ACC) Simulasyon Projesi

Bu proje, cok seritli trafik, algilama belirsizligi ve serit degistirme kararlarinin bir arada nasil etkilesim gosterdigini incelemek icin gelistirilmis bir Python simulasyon ortami sunar. Ozellikle sensor kesintisi veya trafik yogunlugu gibi kosullarda kontrol ve guvenlik katmanlarinin sinirlarini olcum ve testlerle gorunur kilmasi acisindan onem tasir.

## 1. Kontrolcu ve Temel Simulasyon Mantigi
Ana kontrol sinifi src/controller.py icindeki Controller sinifidir (PID kontrolcu degildir; hiz takip komutu, hedef takip mesafesi ve bagil hiz terimini birlestiren distance_control ile zamana bagli carpma/kapama kosuluna bakan safety_control metodlarini kullanir). Zaman adimi dt = 0.05 s olarak calisir.

## 2. Modul Durumu Tablosu
| Modul | Durum | Kullanim Alani |
|---|---|---|
| src/realtime_simulation.py | Ana simulasyon | 3 seritli (3.7 m) trafik, ego arac ve pygame dongusu |
| src/controller.py | Ana simulasyon | Controller sinifi (hiz, mesafe ve guvenlik kontrolu) |
| src/vehicle_model.py | Ana simulasyon | Boylamasi arac kinematigi ve motor/aktarma gecikmesi |
| src/ego_lane_change.py | Ana simulasyon | Serit degistirme uygunluk ve koridor guvenlik kontrolu |
| src/traffic_manager.py, traffic_scenario.py, traffic_lane_change.py, traffic_collision_safety.py | Ana simulasyon | Cok aracli trafik akisi, manevralar ve carpisma denetimi |
| src/sensor.py, sensor_fusion.py, sensor_manager.py | Ana simulasyon | Radar gurultusu, sensor fuzyonu ve hold/failsafe gecisleri |
| src/simulation_logger.py, road_network.py, emergency_scenario.py, lane_keeping.py | Ana simulasyon | Kayit tutma, yol geometrisi, acil senaryo ve serit takibi |
| src/road_conditions.py | Ayri test edildi | Kuru (1.0), islak (0.65), kar (0.30) ve buz (0.10) surtunme deneyleri |
| src/adaptive_controller.py | Ayri test edildi | Bagil hiza gore degisen adaptif zaman araligi deneyleri |
| src/kalman.py, lane_changing.py, scenarios.py | Ayri test / senaryo | Filtre karsilastirmalari ve tek/cok senaryo deney betikleri |

## 3. Yol Kosullari ve Islak Zemin Bulgusu
Ayri yol kosulu deneylerinde (20 m/s baslangic hizi icin acil durma mesafesi kuru zeminde 30.94 m iken islak zeminde 44.60 m, karda 89.67 m ve buzda 256.44 m olculmustur) dusuk surtunme nedeniyle durma mesafesi belirgin sekilde artmakta, acil frenleme senaryolarinda yetersiz baslangic mesafelerinde carpisma cikabilmektedir. Bu nedenle road_conditions.py ana simulasyon dongusune dogrudan entegre edilmemis, ayri deney modulu olarak tutulmustur.

## 4. Sensor Fuzyonu: Normal Kosul vs. Kesinti
- Normal calisma: Mesafe kestirim RMSE degeri ham radarda 0.5355 m, Kalman da 0.3080 m iken fuzyon yaklasiminda 0.3009 m olarak olculmustur (sinirli iyilesme).
- 5 saniyelik sensor kesintisi: Kalman hold RMSE degeri 3.2077 m seviyesine cikarken hareket ongorulu fuzyon yaklasimi 0.7254 m RMSE elde etmistir (kesintide belirgin iyilesme).

## 5. Serit Degistirme Guvenligi ve Stres Testleri
- src/ego_lane_change.py icindeki serit gecis koridoru degerlendirmesi guncellendikten ve TrafficCollisionSafety aktif tutulduktan sonra 100 saniyelik (2000 adim) butunlesik simulasyonda ego arac kaynakli COLLISION_AVOIDANCE_BRAKING olaylari 52 den 0 a inmistir.
- 10 tohumlu stres testinde (606, 909 ve 1001 dahil) 10/10 senaryo carpmasiz (0 carpisma cifti, en dusuk mesafe 9.88 m) tamamlanmistir.
- Daha once hic gorulmemis 40 yeni seed (2001..2040) ile yapilan toplu testte 40/40 carpmasiz, 0 carpisma cifti ve en dusuk takip mesafesi 8.86 m olculmustur.

## 6. Sinirlamalar
- Bu calisma bir yazilim simulasyonudur; gercek bir aracta veya trafik ortaminda denenmemistir.
- Arac ve trafik modelleri basitleştirilmis kinematik/serit varsayimlarina dayanir; lastik-yol dinamigi, egim/viraj ve aktuator detaylari tam kapsamli degildir.
- Elde edilen sayisal sonuclar (81 kombinasyonluk parametre taramasi, 10 seed ve 40 yeni seed stres testleri ile belirli senaryolar) yalnizca bu kod tabanindaki test edilen kosullar icin gecerlidir.

## 7. Gorseller ve Rapor Dosyalari
- results/acc_overview.png
- results/acc_kinematics_jerk.png
- results/acc_lanes_and_sensor_failsafe.png
- results/acc_animation.gif
- results/project_performance_summary.csv
- results/project_performance_summary.txt

## 8. Kurulum, Calistirma ve Test
- Ortam kurulumu: python -m venv .venv && .venv\Scripts\activate && pip install -r requirements.txt
- Derleme ve test: python -m compileall -q src ve python -m pytest -v
- Gorsel ve rapor uretimi: python -m src.generate_visuals ve python -m src.generate_project_report
