# Aether2D

C++17 ile sıfırdan yazılan, nesne yönelimli 2B katı cisim fizik ve çarpışma motoru.
3902 Nesne Yönelimli Programlama C++ dersi dönem projesi. Abdullah TOLAK, 242010080050.

Bu sürüm (v0.5) vize teslimatıdır: matematik kütüphanesi, RigidBody hareket sistemi,
Collider kalıtım hiyerarşisi ve Double Dispatch tabanlı dar faz çarpışma tespiti.

## Derleme

CMake ile (macOS / Linux / Windows):

```sh
cmake -S . -B build
cmake --build build
./build/aether_tests
./build/aether_demo
```

CMake yoksa (macOS / Linux):

```sh
make            # kütüphane + testler + demo
make test       # 56 birim testi
make demo       # vize demosu
```

## Vize demosu

```sh
./build/aether_demo            # bölümler arasında Enter bekler (sunum için)
./build/aether_demo --auto     # beklemeden çalışır
./build/aether_demo --frames 0 # canlı simülasyonu atlar
```

1. Operatör aşırı yüklemeli matematik (Vector2D, Matrix2x2, Transform)
2. Serbest düşme: Semi-Implicit Euler sonucu ile analitik çözümün karşılaştırması, istisna testi
3. Double Dispatch: 3 × 3 şekil çifti, yalnızca `const Collider&` üzerinden
4. Canlı prototip: terminalde hareket eden ve dönen cisimler, çarpışanlar kırmızı

## Dizin yapısı

```
include/aether/
  math/        Vector2D, Matrix2x2, Transform
  dynamics/    RigidBody, Material
  collision/   Collider (soyut), CircleCollider, BoxCollider, PolygonCollider,
               AABB, CollisionManifold, CollisionAlgorithms
  core/        Exceptions (InvalidPhysicsParameterException)
src/           .cpp dosyaları (başlıklarla aynı alt dizinler)
tests/         birim testleri ve bağımlılıksız test çatısı
apps/          demo_vize.cpp
```

## Uygulanan OOP prensipleri

| Prensip | Nerede |
|---|---|
| Kapsülleme | `RigidBody`, `Material`: tüm durum private, setter'larda doğrulama |
| Soyutlama | `Collider` saf sanal arayüz |
| Kalıtım | `CircleCollider`, `BoxCollider`, `PolygonCollider` ← `Collider`; `InvalidPhysicsParameterException` ← `std::invalid_argument` |
| Çok biçimlilik | `checkCollision`, `area`, `inertia`, `computeAABB`, `containsPoint`, `clone` |
| Double Dispatch | `checkCollision` → `checkCollisionWith(...)`; projede hiç `dynamic_cast` yok |
| Operatör aşırı yükleme | `+ - * / += -= *= == != <<` ve tekli `-` |
| RAII / akıllı işaretçi | `RigidBody` çarpışma şekline `std::unique_ptr<Collider>` ile sahip |

## Yol haritası

| Hafta | Konu | Durum |
|---|---|---|
| 1 | Mimari, UML, matematik tasarımı | Tamam |
| 2 | RigidBody, Material, Semi-Implicit Euler | Tamam |
| 3 | Collider hiyerarşisi, AABB | Tamam |
| 4 | Double Dispatch dar faz çarpışma | Tamam |
| 5 | Vize sunumu | Tamam |
| 6 | Impulse Solver, ForceGenerator | |
| 7 | QuadTree geniş faz | |
| 8 | ObjectPool<T> | |
| 9 | Sahne dosyası, CSV telemetri | |
| 10 | Final, 1000+ cisim stres testi | |
