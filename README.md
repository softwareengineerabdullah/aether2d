# Aether2D

C++17 ile sıfırdan yazılan, nesne yönelimli 2B katı cisim fizik ve çarpışma motoru.
3902 Nesne Yönelimli Programlama C++ dersi dönem projesi. Abdullah TOLAK, 242010080050.

Bu sürüm (v1.0) final teslimatıdır. Harici bağımlılık yoktur; SDL2 yalnızca isteğe bağlı
görüntüleyici için gerekir.

## Derleme

CMake yoksa (macOS / Linux):

```sh
make              # kütüphane + testler + tüm uygulamalar
make test         # 115 birim testi
make demo         # vize demosu
make benchmark    # geniş faz kıyaslaması → results/benchmark_broadphase.csv
make viewer       # SDL2 görüntüleyici (isteğe bağlı; brew install sdl2)
```

CMake ile (macOS / Linux / Windows):

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build
```

## Uygulamalar

| Program | Ne yapar |
|---|---|
| `aether_sim <sahne.txt>` | Sahneyi terminalde canlı oynatır (24 bit renkli yarım blok çizim) |
| `aether_sim <sahne.txt> --headless --csv t.csv` | Çizimsiz çalışır, her adımın telemetrisini CSV'ye yazar |
| `aether_sim <sahne.txt> --svg on --at 0,2,4` | Verilen anlarda SVG anlık görüntüsü |
| `aether_viewer <sahne.txt>` | SDL2 penceresi: Boşluk duraklat, T QuadTree hücreleri, B geniş fazı değiştir, tık ile cisim bırak |
| `aether_deneyler [hafta6 … hafta10 \| hepsi]` | Rapor tablolarını üreten deneyler (analitik formüllerle karşılaştırma) |
| `aether_benchmark` | BruteForce ve QuadTree geniş faz kıyaslaması (N = 100 … 16000) |
| `aether_demo` | Vize sunumu demosu |

Örnek sahneler `scenes/` altındadır: `yigin` (15 katlı piramit), `sarkac` (yay zinciri ve
sarkaçlar), `rampa` (dört malzeme, ayrı eğik düzlemler), `yagmur` (1005 cisim),
`stres_2000` (2003 cisim).

### Sahne dosyası biçimi

```
# yorum
scene  name=ornek
sim    dt=1/120 duration=8
world  gravity=0,-9.81 iterations=10 broadphase=quadtree warmstart=on
drag   k1=0.05 k2=0
body   shape=box w=40 h=2 pos=0,-1 static material=wood
body   shape=circle r=0.5 pos=0,5 vel=2,0 material=rubber name=top
body   shape=polygon sides=6 r=0.4 pos=1,3 angle=30 mass=2
body   shape=polygon vertices=0,0;1,0;0,1 pos=3,3 restitution=0.5 friction=0.1
spring a=top anchor=0,10 k=40 damping=0.2          # ya da a=x b=y; rest verilmezse başlangıç uzunluğu
rain   count=200 area=-10,2,10,30 size=0.3..0.7 shapes=circle,box,polygon seed=7
```

Bilinmeyen komut ya da anahtar sessizce yok sayılmaz: `SceneParseException` dosya ve satır
numarasıyla fırlatılır (ör. `yagmur.txt:7: bilinmeyen anahtar: raduis`).

## Mimari

```
PhysicsWorld::step(dt)
  1 kuvvetler        ForceGenerator (polimorfik: Gravity, Spring, Drag)
  2 v += a·dt        RigidBody::integrateForces (Semi-Implicit Euler)
  3 geniş faz        BroadPhase (Strateji deseni: QuadTree | BruteForce)
  4 dar faz          Collider::checkCollision → checkCollisionWith (Double Dispatch)
                     SAT + kırpma (clipping) ile en fazla 2 temas noktası
  5 hazırlık         ImpulseSolver::prepare (sekme hedefleri) → warmStart
  6 çözüm            iterasyonlar × resolve (birikimli itme + Coulomb sürtünmesi)
  7 x += v·dt        RigidBody::integrateVelocity
  8 konum düzeltme   Baumgarte (yüzde 40, slop 1 cm)
```

```
include/aether/
  math/        Vector2D, Matrix2x2, Transform
  core/        Exceptions, QuadTree, ObjectPool<T>
  dynamics/    RigidBody, Material, ImpulseSolver, PhysicsWorld
  collision/   Collider (soyut), CircleCollider, BoxCollider, PolygonCollider, AABB,
               CollisionManifold, CollisionAlgorithms, BroadPhase, VertexBuffer
  forces/      ForceGenerator (soyut), GravityGenerator, SpringForceGenerator, DragForceGenerator
  io/          SceneLoader, TelemetryRecorder
src/           .cpp dosyaları (başlıklarla aynı alt dizinler)
tests/         birim testleri ve bağımlılıksız test çatısı
tools/         AllocCounter (global operator new sayacı, yalnızca ölçüm için)
apps/          sim, viewer_sdl, deneyler, benchmark, demo_vize
scenes/        örnek sahneler
results/       deneylerin ürettiği CSV ve SVG dosyaları
```

## Uygulanan OOP prensipleri

| Prensip | Nerede |
|---|---|
| Kapsülleme | `RigidBody`, `Material`, `ImpulseSolver::Settings`: durum private, setter'larda doğrulama |
| Soyutlama | `Collider`, `ForceGenerator`, `BroadPhase` saf sanal arayüzler |
| Kalıtım | 3 collider, 3 kuvvet üretici, 2 geniş faz stratejisi; 2 istisna sınıfı standart istisnalardan |
| Çok biçimlilik | `checkCollision`, `area`, `inertia`, `computeAABB`, `containsPoint`, `worldOutline`, `applyForce`, `potentialEnergy`, `computePairs` |
| Double Dispatch | `checkCollision` → `checkCollisionWith(...)`; projede hiç `dynamic_cast` yok |
| Şablonlar | `ObjectPool<T, ChunkSize>`, `PhysicsWorld::addForce<T>(args...)`, `QuadTree::forEachPair(F&&)` |
| Tasarım desenleri | Strateji (`BroadPhase`), Nesne Havuzu (`ObjectPool`), Fabrika (`PolygonCollider::regular`, `SceneLoader`) |
| Operatör aşırı yükleme | `+ - * / += -= *= == != <<` ve tekli `-` |
| RAII / akıllı işaretçi | collider'lar `unique_ptr`, cisimler havuzda; `TelemetryRecorder` dosyayı yıkıcıda kapatır |
| İstisnalar | `InvalidPhysicsParameterException`, `SceneParseException` (dosya:satır) |

## Ölçülen sonuçlar

| Ölçüm | Sonuç |
|---|---|
| Geniş faz, 16000 cisim | BruteForce 304 ms → QuadTree 2.4 ms (128x) |
| Tam adım, 2003 cisim | 4.37 ms → 0.28 ms (15x), iki yöntemin sonucu bit bit aynı |
| Dar faz, 1M çokgen testi | 2.000.000 → 0 bellek ayırma, 1.63x hızlı |
| Kararlı durumda `step()` | 0 bellek ayırma (testle doğrulanır) |
| 8000 cisim, 8 s | ort. adım 5.2 ms, kaçan 0, NaN 0 |
| Eğik düzlem (buz / yuvarlanan disk) | analitikten sapma t = 1 s'de %0.9 / %0.8 |

## Bilinen sınırlamalar

- Enerji sapması dt ile birinci derecedendir (Semi-Implicit Euler; e = 1 sekmede dt = 1/120 için %7.9).
- 1 m/s altındaki çarpışmalar sekmez (titremeyi önleyen eşik).
- Sürekli çarpışma tespiti (CCD) yok: çok hızlı ve ince cisimler birbirinin içinden geçebilir.
- Yalnızca konveks şekiller, çokgen başına en fazla 16 köşe.

## Yol haritası

| Hafta | Konu | Durum |
|---|---|---|
| 1 | Mimari, UML, matematik tasarımı | Tamam |
| 2 | RigidBody, Material, Semi-Implicit Euler | Tamam |
| 3 | Collider hiyerarşisi, AABB | Tamam |
| 4 | Double Dispatch dar faz çarpışma | Tamam |
| 5 | Vize sunumu (v0.5) | Tamam |
| 6 | Impulse Solver, ForceGenerator, PhysicsWorld | Tamam |
| 7 | QuadTree geniş faz, Strateji deseni | Tamam |
| 8 | ObjectPool<T>, ayırmasız dar faz | Tamam |
| 9 | Sahne dosyası, CSV telemetri | Tamam |
| 10 | Final: aether_sim, SDL görüntüleyici, 1000+ cisim (v1.0) | Tamam |
