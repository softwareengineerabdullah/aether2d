#include "aether/io/SceneLoader.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <utility>
#include <vector>

#include "aether/collision/BoxCollider.hpp"
#include "aether/collision/CircleCollider.hpp"
#include "aether/collision/PolygonCollider.hpp"
#include "aether/core/Exceptions.hpp"
#include "aether/dynamics/PhysicsWorld.hpp"
#include "aether/forces/DragForceGenerator.hpp"
#include "aether/forces/GravityGenerator.hpp"
#include "aether/forces/SpringForceGenerator.hpp"

namespace aether {

namespace {

constexpr float DEG = 3.14159265358979f / 180.0f;

// Satır içi hata; load() bunu satır numarasıyla SceneParseException'a çevirir.
struct LineError {
    std::string message;
};

std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> parts;
    std::string cur;
    std::istringstream in(s);
    while (std::getline(in, cur, sep)) parts.push_back(cur);
    if (!s.empty() && s.back() == sep) parts.emplace_back();
    return parts;
}

// "2.5", "-3", "1/120" biçimlerini kabul eder; sonda artık karakter kalmamalı.
float parseNumber(const std::string& text, const std::string& key) {
    const auto slash = text.find('/');
    if (slash != std::string::npos) {
        const float den = parseNumber(text.substr(slash + 1), key);
        if (den == 0.0f) throw LineError{key + ": sifira bolme"};
        return parseNumber(text.substr(0, slash), key) / den;
    }
    char* end = nullptr;
    const float v = std::strtof(text.c_str(), &end);
    if (text.empty() || *end != '\0' || !std::isfinite(v)) {
        throw LineError{key + ": sayi bekleniyordu, '" + text + "' bulundu"};
    }
    return v;
}

// Bir satırın "anahtar=değer" ve bayrak listesi. Kullanılmayan anahtar kalırsa
// finish() hata verir: yazım hataları ("radius=" yerine "raduis=") yakalanır.
class LineArgs {
public:
    explicit LineArgs(const std::vector<std::string>& tokens) {
        for (std::size_t i = 1; i < tokens.size(); ++i) {
            const std::string& t = tokens[i];
            const auto eq = t.find('=');
            const std::string key = eq == std::string::npos ? t : t.substr(0, eq);
            if (key.empty()) throw LineError{"bos anahtar: '" + t + "'"};
            if (values_.count(key) || flags_.count(key)) throw LineError{"anahtar iki kez verilmis: " + key};
            if (eq == std::string::npos) flags_.insert(key);
            else values_[key] = t.substr(eq + 1);
        }
    }

    bool has(const std::string& key) const { return values_.count(key) > 0; }

    bool flag(const std::string& name) {
        if (!flags_.count(name)) return false;
        used_.insert(name);
        return true;
    }

    std::string str(const std::string& key) {
        auto it = values_.find(key);
        if (it == values_.end()) throw LineError{"eksik anahtar: " + key};
        used_.insert(key);
        return it->second;
    }
    std::string str(const std::string& key, const std::string& def) { return has(key) ? str(key) : def; }

    float num(const std::string& key) { return parseNumber(str(key), key); }
    float num(const std::string& key, float def) { return has(key) ? num(key) : def; }

    int integer(const std::string& key, int def) {
        if (!has(key)) return def;
        const float v = num(key);
        if (v != std::floor(v)) throw LineError{key + ": tam sayi bekleniyordu"};
        return static_cast<int>(v);
    }

    Vector2D vec(const std::string& key) {
        const auto parts = split(str(key), ',');
        if (parts.size() != 2) throw LineError{key + ": 'x,y' bekleniyordu"};
        return {parseNumber(parts[0], key), parseNumber(parts[1], key)};
    }
    Vector2D vec(const std::string& key, const Vector2D& def) { return has(key) ? vec(key) : def; }

    std::pair<float, float> range(const std::string& key, std::pair<float, float> def) {
        if (!has(key)) return def;
        const std::string s = str(key);
        const auto dots = s.find("..");
        if (dots == std::string::npos) {
            const float v = parseNumber(s, key);
            return {v, v};
        }
        const float lo = parseNumber(s.substr(0, dots), key), hi = parseNumber(s.substr(dots + 2), key);
        if (lo > hi) throw LineError{key + ": alt sinir ust siniri asiyor"};
        return {lo, hi};
    }

    void finish() const {
        for (const auto& kv : values_)
            if (!used_.count(kv.first)) throw LineError{"bilinmeyen anahtar: " + kv.first};
        for (const auto& f : flags_)
            if (!used_.count(f)) throw LineError{"bilinmeyen bayrak: " + f};
    }

private:
    std::map<std::string, std::string> values_;
    std::set<std::string> flags_;
    std::set<std::string> used_;
};

class Parser {
public:
    Parser(PhysicsWorld& world, SceneInfo& info) : world_(world), info_(info) {}

    void command(const std::string& cmd, LineArgs& args) {
        if (cmd == "scene") scene(args);
        else if (cmd == "sim") sim(args);
        else if (cmd == "world") worldCmd(args);
        else if (cmd == "drag") drag(args);
        else if (cmd == "body") body(args);
        else if (cmd == "spring") spring(args);
        else if (cmd == "rain") rain(args);
        else throw LineError{"bilinmeyen komut: " + cmd};
        args.finish();
    }

private:
    void scene(LineArgs& a) { info_.name = a.str("name"); }

    void sim(LineArgs& a) {
        info_.dt = a.num("dt", info_.dt);
        info_.duration = a.num("duration", info_.duration);
        if (!(info_.dt > 0.0f)) throw LineError{"dt pozitif olmali"};
        if (!(info_.duration > 0.0f)) throw LineError{"duration pozitif olmali"};
    }

    void worldCmd(LineArgs& a) {
        if (worldSeen_) throw LineError{"world komutu yalnizca bir kez kullanilabilir"};
        worldSeen_ = true;
        const Vector2D g = a.vec("gravity", {0.0f, -9.81f});
        if (g.x != 0.0f || g.y != 0.0f) {
            world_.addForce<GravityGenerator>(g);
            ++info_.forcesCreated;
        }
        ImpulseSolver::Settings s = world_.solver().settings();
        s.iterations = a.integer("iterations", s.iterations);
        const std::string ws = a.str("warmstart", "on");
        if (ws != "on" && ws != "off") throw LineError{"warmstart: 'on' ya da 'off' olmali"};
        s.warmStarting = ws == "on";
        world_.solver().setSettings(s);

        const std::string bp = a.str("broadphase", "quadtree");
        if (bp == "quadtree") world_.setBroadPhase(std::make_unique<QuadTreeBroadPhase>());
        else if (bp == "brute") world_.setBroadPhase(std::make_unique<BruteForceBroadPhase>());
        else throw LineError{"broadphase: 'quadtree' ya da 'brute' olmali"};
    }

    void drag(LineArgs& a) {
        world_.addForce<DragForceGenerator>(a.num("k1"), a.num("k2", 0.0f));
        ++info_.forcesCreated;
    }

    static Material material(LineArgs& a) {
        Material m;
        const std::string preset = a.str("material", "");
        if (preset == "rubber") m = Material::rubber();
        else if (preset == "wood") m = Material::wood();
        else if (preset == "steel") m = Material::steel();
        else if (preset == "ice") m = Material::ice();
        else if (!preset.empty()) throw LineError{"bilinmeyen malzeme: " + preset + " (rubber, wood, steel, ice)"};
        if (a.has("restitution")) m.setRestitution(a.num("restitution"));
        if (a.has("friction")) m.setFriction(a.num("friction"));
        return m;
    }

    static std::unique_ptr<Collider> shape(LineArgs& a) {
        const std::string kind = a.str("shape");
        if (kind == "circle") return std::make_unique<CircleCollider>(a.num("r"));
        if (kind == "box") return std::make_unique<BoxCollider>(a.num("w"), a.num("h"));
        if (kind == "polygon") {
            if (a.has("vertices")) {
                std::vector<Vector2D> v;
                for (const std::string& p : split(a.str("vertices"), ';')) {
                    const auto xy = split(p, ',');
                    if (xy.size() != 2) throw LineError{"vertices: 'x,y;x,y;...' bekleniyordu"};
                    v.emplace_back(parseNumber(xy[0], "vertices"), parseNumber(xy[1], "vertices"));
                }
                return std::make_unique<PolygonCollider>(std::move(v));
            }
            return std::make_unique<PolygonCollider>(PolygonCollider::regular(a.integer("sides", 5), a.num("r")));
        }
        throw LineError{"bilinmeyen sekil: " + kind + " (circle, box, polygon)"};
    }

    void body(LineArgs& a) {
        BodyDef d;
        d.collider = shape(a);
        d.position = a.vec("pos", {0.0f, 0.0f});
        d.angle = a.num("angle", 0.0f) * DEG;          // dosyada derece, içeride radyan
        d.velocity = a.vec("vel", {0.0f, 0.0f});
        d.angularVelocity = a.num("spin", 0.0f);
        d.mass = a.flag("static") ? 0.0f : a.num("mass", 1.0f);
        d.material = material(a);
        const std::string name = a.str("name", "");
        if (!name.empty() && info_.named.count(name)) throw LineError{"ayni isimde ikinci cisim: " + name};
        RigidBody* b = world_.createBody(std::move(d));
        ++info_.bodiesCreated;
        if (!name.empty()) info_.named[name] = b;
    }

    RigidBody* named(LineArgs& a, const std::string& key) {
        const std::string n = a.str(key);
        auto it = info_.named.find(n);
        if (it == info_.named.end()) throw LineError{key + ": '" + n + "' adinda cisim yok (once tanimlanmali)"};
        return it->second;
    }

    void spring(LineArgs& a) {
        RigidBody* first = named(a, "a");
        const float k = a.num("k");
        const float damping = a.num("damping", 0.0f);
        if (a.has("b")) {
            RigidBody* second = named(a, "b");
            const float rest = a.num("rest", (second->position() - first->position()).length());
            world_.addForce<SpringForceGenerator>(first, second, k, rest, damping);
        } else {
            const Vector2D anchor = a.vec("anchor");
            const float rest = a.num("rest", (anchor - first->position()).length());
            world_.addForce<SpringForceGenerator>(first, anchor, k, rest, damping);
        }
        ++info_.forcesCreated;
    }

    void rain(LineArgs& a) {
        const int count = a.integer("count", 0);
        if (count <= 0) throw LineError{"count pozitif olmali"};
        const auto area = split(a.str("area"), ',');
        if (area.size() != 4) throw LineError{"area: 'x0,y0,x1,y1' bekleniyordu"};
        const float x0 = parseNumber(area[0], "area"), y0 = parseNumber(area[1], "area");
        const float x1 = parseNumber(area[2], "area"), y1 = parseNumber(area[3], "area");
        if (x0 >= x1 || y0 >= y1) throw LineError{"area: x0 < x1 ve y0 < y1 olmali"};
        const auto size = a.range("size", {0.3f, 0.7f});
        if (!(size.first > 0.0f)) throw LineError{"size pozitif olmali"};

        std::vector<std::string> shapes = split(a.str("shapes", "circle,box,polygon"), ',');
        for (const std::string& s : shapes)
            if (s != "circle" && s != "box" && s != "polygon") throw LineError{"shapes: bilinmeyen sekil " + s};
        const Material mat = material(a);
        const float mass = a.num("mass", 1.0f);

        std::mt19937 rng(static_cast<unsigned>(a.integer("seed", 1)));
        std::uniform_real_distribution<float> px(x0, x1), py(y0, y1), sz(size.first, size.second), ang(0.0f, 6.2831853f);
        std::uniform_int_distribution<int> sides(3, 8);
        world_.reserveBodies(world_.bodyCount() + static_cast<std::size_t>(count));
        // Cisimler iç içe doğmasın: çevreleyen daireler çakışırsa konum yeniden çekilir
        // (en fazla 30 deneme; alan çok darsa son deneme kabul edilir).
        std::vector<std::pair<Vector2D, float>> placed;
        placed.reserve(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i) {
            BodyDef d;
            const std::string& kind = shapes[static_cast<std::size_t>(i) % shapes.size()];
            const float s = sz(rng);
            float radius = s;
            if (kind == "circle") d.collider = std::make_unique<CircleCollider>(s);
            else if (kind == "box") {
                const float h = sz(rng) * 2.0f;
                d.collider = std::make_unique<BoxCollider>(s * 2.0f, h);
                radius = std::sqrt(s * s + h * h * 0.25f);
            } else d.collider = std::make_unique<PolygonCollider>(PolygonCollider::regular(sides(rng), s));

            for (int attempt = 0; attempt < 30; ++attempt) {
                d.position = {px(rng), py(rng)};
                bool free = true;
                for (const auto& p : placed) {
                    const float r = p.second + radius;
                    if ((p.first - d.position).lengthSquared() < r * r) {
                        free = false;
                        break;
                    }
                }
                if (free) break;
            }
            placed.emplace_back(d.position, radius);
            d.angle = ang(rng);
            d.mass = mass;
            d.material = mat;
            world_.createBody(std::move(d));
        }
        info_.bodiesCreated += count;
    }

    PhysicsWorld& world_;
    SceneInfo& info_;
    bool worldSeen_{false};
};

} // namespace

SceneInfo SceneLoader::load(std::istream& in, PhysicsWorld& world, const std::string& sourceName) {
    SceneInfo info;
    Parser parser(world, info);
    std::string line;
    int lineNo = 0;
    while (std::getline(in, line)) {
        ++lineNo;
        const auto hash = line.find('#');
        if (hash != std::string::npos) line.erase(hash);
        std::istringstream tok(line);
        std::vector<std::string> tokens;
        for (std::string t; tok >> t;) tokens.push_back(t);
        if (tokens.empty()) continue;
        try {
            LineArgs args(tokens);
            parser.command(tokens[0], args);
        } catch (const LineError& e) {
            throw SceneParseException(sourceName, lineNo, e.message);
        } catch (const InvalidPhysicsParameterException& e) {
            // Fizik doğrulaması (ör. negatif yarıçap) hangi satırdan geldiğini bilmez
            throw SceneParseException(sourceName, lineNo, e.what());
        }
    }
    return info;
}

SceneInfo SceneLoader::loadFile(const std::string& path, PhysicsWorld& world) {
    std::ifstream in(path);
    if (!in) throw SceneParseException(path, 0, "dosya acilamadi");
    return load(in, world, path);
}

SceneInfo SceneLoader::loadString(const std::string& text, PhysicsWorld& world) {
    std::istringstream in(text);
    return load(in, world);
}

} // namespace aether
