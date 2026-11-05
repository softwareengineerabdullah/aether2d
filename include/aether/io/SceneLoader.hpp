#pragma once

#include <istream>
#include <map>
#include <string>

namespace aether {

class PhysicsWorld;
class RigidBody;

// Sahne dosyasından okunan, dünyanın dışındaki bilgiler.
struct SceneInfo {
    std::string name{"adsiz"};
    float dt{1.0f / 120.0f};
    float duration{10.0f};                             // saniye
    int bodiesCreated{0};
    int forcesCreated{0};
    std::map<std::string, RigidBody*> named;           // name= verilmiş cisimler
};

// Metin tabanlı sahne biçimi. Her satır bir komut ve "anahtar=değer" çiftleridir;
// '#' sonrası yorumdur. Örnek:
//
//   scene name=yigin
//   sim   dt=1/120 duration=8
//   world gravity=0,-9.81 iterations=10 broadphase=quadtree
//   body  shape=box w=40 h=2 pos=0,-1 static
//   body  shape=circle r=0.5 pos=0,5 material=rubber name=top
//   spring a=top anchor=0,10 k=40 damping=0.2
//   rain  count=200 area=-10,2,10,30 size=0.3..0.7 seed=7
//
// Bilinmeyen komut ya da anahtar (yazım hatası) sessizce yok sayılmaz; satır
// numarasıyla SceneParseException fırlatılır. Fizik doğrulama hataları
// (negatif yarıçap vb.) da aynı istisnaya satır bilgisiyle sarılır.
class SceneLoader {
public:
    static SceneInfo loadFile(const std::string& path, PhysicsWorld& world);
    static SceneInfo load(std::istream& in, PhysicsWorld& world, const std::string& sourceName = "<metin>");
    static SceneInfo loadString(const std::string& text, PhysicsWorld& world);
};

} // namespace aether
