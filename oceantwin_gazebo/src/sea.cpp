// Draws the sea in Gazebo with the shaders that "oceantwin gazebo" writes for a scenario.
//
// The plugin belongs to a visual. It replaces its shape by a disc that is fine near the camera, and gives
// the shaders the time, the ships that make waves and their tracks. It works for sensors and for the window.
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <gz/msgs/float_v.pb.h>

#include <gz/common/Console.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/Mesh.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/ShaderParams.hh>
#include <gz/rendering/Visual.hh>
#include <gz/transport/Node.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/rendering/Events.hh>

#include <gz/rendering/ogre2/Ogre2Geometry.hh>
#include <gz/rendering/ogre2/Ogre2Material.hh>
#ifdef __GNUC__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
#include <OgreHlmsDatablock.h>
#include <Hlms/Pbs/OgreHlmsPbsDatablock.h>
#include <OgreHlmsSamplerblock.h>
#include <OgreItem.h>
#include <OgreMaterial.h>
#include <OgreMovableObject.h>
#include <OgrePass.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>
#include <OgreSubItem.h>
#include <OgreTextureGpu.h>
#include <OgreTechnique.h>
#include <OgreTextureUnitState.h>
#ifdef __GNUC__
#pragma GCC diagnostic pop
#endif

namespace oceantwin
{
using namespace gz;

constexpr int kRows = 130;    // groups of four numbers in the table of the ship waves, 2 POINTS in wake.py
constexpr int kWake = 16 + 4 * kRows;   // numbers for each ship in the message of the simulator, see wake_values in gazebo.py
constexpr int kTrack = 20;  // points of the track of each ship, the same number as in the shader

struct Ship
{
  std::string name;
  float length, beam, draft, offset;
  rendering::VisualPtr visual;
  std::deque<std::array<double, 3>> track;  // x, y, time
  double speed = 0.0, x = 0.0, y = 0.0, yaw = 0.0, time = -1.0;
  std::deque<std::array<float, 2>> splash;  // time, speed of the water that rises along the stem
};

// A deck that can be flooded. The simulator sends three numbers for every point, see deck_values in gazebo.py.
struct Deck
{
  std::string ship;
  std::vector<double> points;   // x, y, z
  std::vector<int> triangles;
  int columns{2};               // points across the deck
  std::vector<float> foam;
  rendering::MaterialPtr material;
  Ogre::Pass *pass{nullptr};
  float time{0.0f};
};

constexpr size_t kBodies = 4;  // that throw a shadow at the same time, as in seabed.frag.glsl

// A lamp of a vehicle that dives. Place and direction are in the axes of the vehicle.
struct Lamp
{
  std::string vehicle;
  math::Vector3d place, direction;
  float strength, width;
  rendering::VisualPtr visual;
};

// Something that throws a shadow on the ground, a box with the size of the vehicle
struct Body
{
  std::string vehicle;
  math::Vector3d size;
  rendering::VisualPtr visual;
};

class Sea : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate
{
  public: void Configure(const sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                         sim::EntityComponentManager &, sim::EventManager &_events) override
  {
    this->entity = _entity;
    this->sdf = _sdf->Clone();
    for (auto e = this->sdf->FindElement("ship"); e; e = e->GetNextElement("ship"))
    {
      Ship s;
      s.name = e->Get<std::string>("name");
      s.length = e->Get<float>("length");
      s.beam = e->Get<float>("beam");
      s.draft = e->Get<float>("draft");
      s.offset = e->Get<float>("offset");
      this->ships.push_back(s);
    }
    for (auto e = this->sdf->FindElement("deck"); e; e = e->GetNextElement("deck"))
    {
      Deck d;
      d.ship = e->Get<std::string>("ship");
      d.columns = std::max(2, e->Get<int>("columns"));
      std::istringstream points(e->Get<std::string>("points")), triangles(e->Get<std::string>("triangles"));
      for (double x; points >> x;)
        d.points.push_back(x);
      for (int k; triangles >> k;)
        d.triangles.push_back(k);
      d.foam.resize(d.points.size() / 3, 0.0f);
      this->decks.push_back(d);
    }
    for (auto e = this->sdf->FindElement("lamp"); e; e = e->GetNextElement("lamp"))
      this->lamps.push_back({e->Get<std::string>("vehicle"), e->Get<math::Vector3d>("place"), e->Get<math::Vector3d>("direction"),
                             e->Get<float>("strength"), e->Get<float>("width"), nullptr});
    for (auto e = this->sdf->FindElement("body"); e; e = e->GetNextElement("body"))
      this->bodies.push_back({e->Get<std::string>("name"), e->Get<math::Vector3d>("size"), nullptr});
    this->node.Subscribe("/oceantwin/wakes", &Sea::OnWakes, this);
    this->connection = _events.Connect<sim::events::SceneUpdate>([this] { this->Draw(); });
    this->end = _events.Connect<sim::events::RenderTeardown>([this]
    {
      for (auto &s : this->ships)
        s.visual.reset();
      for (auto &d : this->decks)
      {
        d.pass = nullptr;
        d.material.reset();
      }
      for (auto &l : this->lamps)
        l.visual.reset();
      for (auto &b : this->bodies)
        b.visual.reset();
      this->passes.clear();
      this->others.clear();
      this->solid.clear();
      this->pictures.clear();
      this->copied.clear();
      this->material.reset();
      this->sprayPass = nullptr;
      this->sprayMaterial.reset();
      this->scene.reset();
      this->failed = true;
    });
  }

  public: void PreUpdate(const sim::UpdateInfo &_info, sim::EntityComponentManager &) override
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->time = std::chrono::duration<double>(_info.simTime).count();
  }

  // The waves of the ships, calculated by the simulator
  private: void OnWakes(const msgs::Float_V &_msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->wakes.assign(_msg.data().begin(), _msg.data().end());
  }

  private: rendering::VisualPtr Find(const std::function<bool(const rendering::VisualPtr &)> &_is) const
  {
    for (unsigned int i = 0; i < this->scene->VisualCount(); ++i)
    {
      auto v = this->scene->VisualByIndex(i);
      if (v && _is(v))
        return v;
    }
    return nullptr;
  }

  // A disc of rings. The distance of the points grows with the distance from the middle.
  private: static const common::Mesh *Disc()
  {
    const std::string name = "oceantwin_sea_disc";
    auto *manager = common::MeshManager::Instance();
    if (manager->HasMesh(name))
      return manager->MeshByName(name);
    constexpr int rings = 380, spokes = 360;
    constexpr double first = 0.15, last = 14000.0;
    common::SubMesh sub("disc");
    sub.SetPrimitiveType(common::SubMesh::TRIANGLES);
    auto add = [&sub](double x, double y)
    {
      sub.AddVertex(x, y, 0.0);
      sub.AddNormal(0.0, 0.0, 1.0);
      sub.AddTexCoord(0.0, 0.0);
    };
    add(0.0, 0.0);
    for (int r = 0; r < rings; ++r)
    {
      const double radius = first * std::pow(last / first, double(r) / (rings - 1));
      for (int s = 0; s < spokes; ++s)
      {
        const double a = 2.0 * GZ_PI * (s + 0.5 * (r % 2)) / spokes;
        add(radius * std::cos(a), radius * std::sin(a));
      }
    }
    auto triangle = [&sub](int a, int b, int c)
    {
      for (int k : {a, b, c, a, c, b})  // both sides: the surface is also seen from below
        sub.AddIndex(k);
    };
    for (int s = 0; s < spokes; ++s)
      triangle(0, 1 + s, 1 + (s + 1) % spokes);
    for (int r = 0; r + 1 < rings; ++r)
      for (int s = 0; s < spokes; ++s)
      {
        const int n = (s + 1) % spokes, a = 1 + r * spokes, b = a + spokes;
        if (r % 2 == 0)
        {
          triangle(a + s, b + s, a + n);
          triangle(a + n, b + s, b + n);
        }
        else
        {
          triangle(a + s, b + s, b + n);
          triangle(a + s, b + n, a + n);
        }
      }
    auto mesh = std::make_unique<common::Mesh>();
    mesh->SetName(name);
    mesh->AddSubMesh(sub);
    manager->AddMesh(mesh.release());
    return manager->MeshByName(name);
  }

  // Four corners for every cloud of drops. The shader puts them in their place.
  private: static const common::Mesh *Clouds(int _count)
  {
    const std::string name = "oceantwin_spray_" + std::to_string(_count);
    auto *manager = common::MeshManager::Instance();
    if (manager->HasMesh(name))
      return manager->MeshByName(name);
    common::SubMesh sub;
    sub.SetPrimitiveType(common::SubMesh::TRIANGLES);
    auto add = [&sub](double x, double y, double z)
    {
      sub.AddVertex(x, y, z);
      sub.AddNormal(0.0, 0.0, 1.0);
      sub.AddTexCoord(0.0, 0.0);
    };
    for (int i = 0; i < _count; ++i)
    {
      for (int c = 0; c < 4; ++c)
        add(i, c, 0.0);
      for (int k : {0, 1, 2, 0, 2, 3})
        sub.AddIndex(4 * i + k);
    }
    // Two far points, so that the renderer never thinks that the clouds are out of sight
    add(-3e4, -3e4, -500.0);
    add(3e4, 3e4, 500.0);
    for (int k : {0, 1, 0})
      sub.AddIndex(4 * _count + k);
    auto mesh = std::make_unique<common::Mesh>();
    mesh->SetName(name);
    mesh->AddSubMesh(sub);
    manager->AddMesh(mesh.release());
    return manager->MeshByName(name);
  }

  private: void Spray(const rendering::VisualPtr &_parent)
  {
    const auto vertex = this->sdf->Get<std::string>("spray_vertex", "").first;
    if (vertex.empty() || this->ships.empty())
      return;
    rendering::MeshDescriptor shape;
    const int count = this->sdf->Get<int>("clouds", 260).first * int(this->ships.size());
    shape.meshName = "oceantwin_spray_" + std::to_string(count);
    shape.mesh = Clouds(count);
    auto visual = this->scene->CreateVisual();
    visual->AddGeometry(this->scene->CreateMesh(shape));
    this->sprayMaterial = this->scene->CreateMaterial();
    this->sprayMaterial->SetVertexShader(vertex);
    this->sprayMaterial->SetFragmentShader(this->sdf->Get<std::string>("spray_fragment"));
    this->sprayMaterial->SetCastShadows(false);
    auto vs = this->sprayMaterial->VertexShaderParams();
    if (!vs)
    {
      gzerr << "The shaders of the spray could not be loaded." << std::endl;
      return;
    }
    (*vs)["uTime"] = 0.0f;
    (*vs)["viewproj_matrix"] = 1;
    (*vs)["camera_position"] = 1;
    (*vs)["uShip"].InitializeBuffer(8 * this->Count());
    for (auto e = this->sdf->FindElement("texture"); e; e = e->GetNextElement("texture"))
    {
      const auto name = e->Get<std::string>("name");
      if (e->Get<bool>("vertex", false).first)
        (*vs)[name].SetTexture(e->Get<std::string>("file"), rendering::ShaderParam::PARAM_TEXTURE);
      else if (name == "uNoise")
        (*this->sprayMaterial->FragmentShaderParams())[name].SetTexture(e->Get<std::string>("file"), rendering::ShaderParam::PARAM_TEXTURE);
    }
    visual->SetMaterial(this->sprayMaterial, false);
    this->sprayMaterial->PreRender();
    this->sprayPass = std::dynamic_pointer_cast<rendering::Ogre2Material>(this->sprayMaterial)->Material()->getTechnique(0u)->getPass(0);
    Ogre::HlmsBlendblock blend;
    blend.setBlendType(Ogre::SBT_TRANSPARENT_ALPHA);
    this->sprayPass->setBlendblock(blend);
    Ogre::HlmsMacroblock macro;
    macro.mDepthWrite = false;
    macro.mCullMode = Ogre::CULL_NONE;
    this->sprayPass->setMacroblock(macro);
    _parent->AddChild(visual);
  }

  // The surface of the water on a deck. It belongs to the ship and moves with it.
  private: void Flood(Deck &_deck, const rendering::VisualPtr &_ship)
  {
    static int number = 0;
    const std::string name = "oceantwin_deck_" + std::to_string(number++);
    common::SubMesh sub;
    sub.SetPrimitiveType(common::SubMesh::TRIANGLES);
    for (size_t i = 0; i < _deck.foam.size(); ++i)
    {
      sub.AddVertex(_deck.points[3 * i], _deck.points[3 * i + 1], _deck.points[3 * i + 2]);
      sub.AddNormal(0.0, 0.0, 1.0);
      sub.AddTexCoord(double(i), 0.0);
    }
    for (int k : _deck.triangles)
      sub.AddIndex(k);
    auto mesh = std::make_unique<common::Mesh>();
    mesh->SetName(name);
    mesh->AddSubMesh(sub);
    auto *manager = common::MeshManager::Instance();
    manager->AddMesh(mesh.release());
    rendering::MeshDescriptor shape;
    shape.meshName = name;
    shape.mesh = manager->MeshByName(name);
    auto visual = this->scene->CreateVisual();
    visual->AddGeometry(this->scene->CreateMesh(shape));
    _deck.material = this->scene->CreateMaterial();
    _deck.material->SetVertexShader(this->sdf->Get<std::string>("deck_vertex"));
    _deck.material->SetFragmentShader(this->sdf->Get<std::string>("deck_fragment"));
    _deck.material->SetCastShadows(false);
    auto vs = _deck.material->VertexShaderParams(), fs = _deck.material->FragmentShaderParams();
    if (!vs || !fs)
    {
      gzerr << "The shaders of the water on deck could not be loaded." << std::endl;
      _deck.triangles.clear();
      return;
    }
    (*fs)["uTime"] = 0.0f;
    (*fs)["camera_position"] = 1;
    for (auto e = this->sdf->FindElement("texture"); e; e = e->GetNextElement("texture"))
    {
      const auto texture = e->Get<std::string>("name");
      if (texture == "uFoam" || texture == "uEnv" || texture == "uNoise")
        (*fs)[texture].SetTexture(e->Get<std::string>("file"),
            texture == "uEnv" ? rendering::ShaderParam::PARAM_TEXTURE_CUBE : rendering::ShaderParam::PARAM_TEXTURE);
    }
    visual->SetMaterial(_deck.material, false);
    _deck.material->PreRender();
    _deck.pass = std::dynamic_pointer_cast<rendering::Ogre2Material>(_deck.material)->Material()->getTechnique(0u)->getPass(0);
    auto params = _deck.pass->getVertexProgramParameters();
    params->setNamedAutoConstant("world_matrix", Ogre::GpuProgramParameters::ACT_WORLD_MATRIX);
    params->setNamedAutoConstant("worldviewproj_matrix", Ogre::GpuProgramParameters::ACT_WORLDVIEWPROJ_MATRIX);
    Ogre::HlmsBlendblock blend;
    blend.setBlendType(Ogre::SBT_TRANSPARENT_ALPHA);
    _deck.pass->setBlendblock(blend);
    Ogre::HlmsMacroblock macro;
    macro.mDepthWrite = false;
    macro.mCullMode = Ogre::CULL_NONE;
    _deck.pass->setMacroblock(macro);
    this->Smooth(_deck.pass);
    _ship->AddChild(visual);
  }

  // Gazebo reads the textures of a shader without a filter.
  private: static void Smooth(Ogre::Pass *_pass)
  {
    Ogre::HlmsSamplerblock smooth;
    smooth.setFiltering(Ogre::TFO_TRILINEAR);
    smooth.setAddressingMode(Ogre::TAM_WRAP);
    Ogre::HlmsSamplerblock edge = smooth;  // the faces of a cube must not repeat
    edge.setAddressingMode(Ogre::TAM_CLAMP);
    for (unsigned short i = 0; i < _pass->getNumTextureUnitStates(); ++i)
    {
      auto *unit = _pass->getTextureUnitState(i);
      unit->setSamplerblock(unit->getName() == "uEnv" ? edge : smooth);
    }
  }

  // Hands over the water on the decks. Fast water makes foam, which stays for some seconds.
  private: void Decks(const std::vector<float> &_values, double _t)
  {
    size_t at = kWake * this->Count();
    for (auto &d : this->decks)
    {
      const size_t n = d.foam.size();
      if (!d.pass && !d.triangles.empty())
        for (auto &s : this->ships)
          if (s.name == d.ship && s.visual)
            this->Flood(d, s.visual);
      if (d.pass && at + 3 * n <= _values.size())
      {
        const float dt = std::clamp(static_cast<float>(_t) - d.time, 0.0f, 0.5f);
        d.time = static_cast<float>(_t);
        std::vector<float> water(4 * n);
        const std::vector<float> old = d.foam;
        const int columns = d.columns, rows = static_cast<int>(n) / columns;
        const double *p = d.points.data();
        const double long_ = std::abs(p[3 * columns] - p[0]) + 1e-6;
        for (size_t i = 0; i < n; ++i)
        {
          const float h = _values[at + 3 * i], u = _values[at + 3 * i + 1], v = _values[at + 3 * i + 2];
          // The foam moves with the water. The next column lies to starboard, so against y.
          const int row = static_cast<int>(i) / columns, column = static_cast<int>(i) % columns;
          const double wide = std::abs(p[3 * (row * columns + 1) + 1] - p[3 * row * columns + 1]) + 1e-6;
          const double x = std::clamp(row - u * dt / long_, 0.0, rows - 1.0), y = std::clamp(column + v * dt / wide, 0.0, columns - 1.0);
          const int a = std::min(static_cast<int>(x), rows - 2), b = std::min(static_cast<int>(y), columns - 2);
          const float f = static_cast<float>(x - a), g = static_cast<float>(y - b);
          const float *o = old.data() + a * columns + b;
          const float moved = (1.0f - f) * ((1.0f - g) * o[0] + g * o[1]) + f * ((1.0f - g) * o[columns] + g * o[columns + 1]);
          const float fast = std::clamp((std::hypot(u, v) - 1.0f) / 4.0f, 0.0f, 1.0f) * std::clamp(h / 0.4f, 0.0f, 1.0f);
          d.foam[i] = std::max(moved * std::exp(-dt / 6.0f), fast);
          water[4 * i] = h;
          water[4 * i + 1] = u;
          water[4 * i + 2] = v;
          water[4 * i + 3] = d.foam[i];
        }
        auto params = d.pass->getVertexProgramParameters();
        params->setNamedConstant("uDeck", water.data(), n, 4);
        d.pass->getFragmentProgramParameters()->setNamedConstant("uTime", static_cast<Ogre::Real>(_t));
      }
      at += 3 * n;
    }
  }

  // Gives a visual the shaders of the sea. below: 1 for the surface that cameras under water see, 0 for the others
  private: rendering::MaterialPtr Surface(const rendering::VisualPtr &_visual, float _below)
  {
    auto material = this->scene->CreateMaterial();
    material->SetVertexShader(this->sdf->Get<std::string>("vertex"));
    material->SetFragmentShader(this->sdf->Get<std::string>("fragment"));
    material->SetCastShadows(false);
    auto vs = material->VertexShaderParams(), fs = material->FragmentShaderParams();
    if (!vs || !fs)
    {
      gzerr << "The shaders of the sea could not be loaded." << std::endl;
      this->failed = true;
      return nullptr;
    }
    (*vs)["uTime"] = 0.0f;
    (*fs)["uTime"] = 0.0f;
    (*vs)["uBelow"] = _below;
    (*vs)["viewproj_matrix"] = 1;
    (*vs)["camera_position"] = 1;
    (*fs)["camera_position"] = 1;
    this->Textures(vs, fs, "uEnv uFoam uSlopes0 uSlopes1 uSlopes2 uSlopes3 uChart uBack uBend uCaustic uNoise");
    const uint32_t n = this->Count();
    (*vs)["uShip"].InitializeBuffer(8 * n);
    (*fs)["uShip"].InitializeBuffer(8 * n);
    (*vs)["uCenter"].InitializeBuffer(2);
    (*fs)["uTrack"].InitializeBuffer(3 * n * kTrack);
    _visual->SetMaterial(material, false);
    material->PreRender();  // hands over the textures

    // The values are set directly from now on.
    auto material2 = std::dynamic_pointer_cast<rendering::Ogre2Material>(material);
    if (!material2)
    {
      gzerr << "The sea needs the render engine ogre2." << std::endl;
      this->failed = true;
      return nullptr;
    }
    this->passes.push_back(material2->Material()->getTechnique(0u)->getPass(0));
    this->Smooth(this->passes.back());
    return material;
  }

  // The textures whose names are in the list
  private: void Textures(const rendering::ShaderParamsPtr &_vs, const rendering::ShaderParamsPtr &_fs, const std::string &_names)
  {
    for (auto e = this->sdf->FindElement("texture"); e; e = e->GetNextElement("texture"))
    {
      const auto name = e->Get<std::string>("name"), file = e->Get<std::string>("file");
      if ((" " + _names + " ").find(" " + name + " ") == std::string::npos)
        continue;
      const bool cube = e->Get<bool>("cube", false).first;
      auto &params = e->Get<bool>("vertex", false).first ? *_vs : *_fs;
      params[name].SetTexture(file, cube ? rendering::ShaderParam::PARAM_TEXTURE_CUBE : rendering::ShaderParam::PARAM_TEXTURE);
    }
  }

  // Layers of cubes. The shader puts them around the camera.
  private: static const common::Mesh *Cubes(int _count)
  {
    const std::string name = "oceantwin_water_" + std::to_string(_count);
    auto *manager = common::MeshManager::Instance();
    if (manager->HasMesh(name))
      return manager->MeshByName(name);
    common::SubMesh sub;
    sub.SetPrimitiveType(common::SubMesh::TRIANGLES);
    auto add = [&sub](double x, double y, double z, double layer)
    {
      sub.AddVertex(x, y, z);
      sub.AddNormal(0.0, 0.0, 1.0);
      sub.AddTexCoord(layer, 0.0);
    };
    for (int i = 0; i < _count; ++i)
    {
      for (int c = 0; c < 8; ++c)
        add(c & 1 ? 1.0 : -1.0, c & 2 ? 1.0 : -1.0, c & 4 ? 1.0 : -1.0, i);
      for (int k : {0, 1, 3, 0, 3, 2, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 3, 7, 2, 7, 6, 0, 2, 6, 0, 6, 4, 1, 3, 7, 1, 7, 5})
        sub.AddIndex(8 * i + k);
    }
    // Two far points, so that the renderer never thinks that the cubes are out of sight
    add(-3e4, -3e4, -500.0, 0.0);
    add(3e4, 3e4, 500.0, 0.0);
    for (int k : {0, 1, 0})
      sub.AddIndex(8 * _count + k);
    auto mesh = std::make_unique<common::Mesh>();
    mesh->SetName(name);
    mesh->AddSubMesh(sub);
    manager->AddMesh(mesh.release());
    return manager->MeshByName(name);
  }

  // Objects of a later group are drawn after those of an earlier one. Everything else in Gazebo is in group 10.
  private: static void Order(const rendering::GeometryPtr &_shape, int _group)
  {
    if (auto g = std::dynamic_pointer_cast<rendering::Ogre2Geometry>(_shape))
      if (g->OgreObject())
        g->OgreObject()->setRenderQueueGroup(static_cast<Ogre::uint8>(_group));
  }

  // What only cameras under water see: the ground, the water itself in eight steps (see water.frag.glsl), the surface from below.
  private: void Underwater(const rendering::VisualPtr &_parent, const rendering::MeshDescriptor &_disc)
  {
    const auto vertex = this->sdf->Get<std::string>("water_vertex", "").first;
    if (vertex.empty())
      return;
    const int layers = this->sdf->Get<int>("layers", 64).first;
    for (int step = -1; step < 8; ++step)
    {
      const bool ground = step < 0, layer = step > 0 && step < 4;
      rendering::MeshDescriptor shape = _disc;
      if (!ground)
      {
        shape.meshName = "oceantwin_water_" + std::to_string(layer ? layers : 1);
        shape.mesh = Cubes(layer ? layers : 1);
      }
      auto visual = this->scene->CreateVisual();
      auto mesh = this->scene->CreateMesh(shape);
      visual->AddGeometry(mesh);
      auto material = this->scene->CreateMaterial();
      material->SetVertexShader(ground ? this->sdf->Get<std::string>("seabed_vertex") : vertex);
      material->SetFragmentShader(this->sdf->Get<std::string>(ground ? "seabed_fragment" : "water_fragment"));
      material->SetCastShadows(false);
      auto vs = material->VertexShaderParams(), fs = material->FragmentShaderParams();
      if (!vs || !fs)
      {
        gzerr << "The shaders of the water could not be loaded." << std::endl;
        return;
      }
      (*vs)["uTime"] = 0.0f;
      (*vs)["viewproj_matrix"] = 1;
      (*vs)["camera_position"] = 1;
      (*fs)["camera_position"] = 1;
      (*fs)["uTime"] = 0.0f;
      if (!ground)
      {
        (*fs)["uStep"] = step;
        (*fs)["viewproj_matrix"] = 1;
      }
      this->Textures(vs, fs, "uCaustic uChart uBack uBend uNoise");
      visual->SetMaterial(material, false);
      material->PreRender();
      auto *pass = std::dynamic_pointer_cast<rendering::Ogre2Material>(material)->Material()->getTechnique(0u)->getPass(0);
      this->Smooth(pass);
      if (ground)
        Order(mesh, 28);
      else if (step == 7)
      {
        Ogre::HlmsMacroblock macro;
        macro.mDepthWrite = false;
        macro.mCullMode = Ogre::CULL_NONE;
        pass->setMacroblock(macro);
        Order(mesh, 214);  // after the sky
      }
      else
      {
        constexpr uint8_t color[3] = {Ogre::HlmsBlendblock::BlendChannelRed, Ogre::HlmsBlendblock::BlendChannelGreen,
                                      Ogre::HlmsBlendblock::BlendChannelBlue};
        constexpr uint8_t alpha = Ogre::HlmsBlendblock::BlendChannelAlpha;
        Ogre::HlmsBlendblock blend;
        blend.mSeparateBlend = true;
        blend.mSourceBlendFactorAlpha = Ogre::SBF_ONE;
        blend.mDestBlendFactorAlpha = layer ? Ogre::SBF_ONE : Ogre::SBF_ZERO;
        blend.mBlendOperationAlpha = layer ? Ogre::SBO_MIN : Ogre::SBO_ADD;
        blend.mSourceBlendFactor = step == 0 ? Ogre::SBF_DEST_COLOUR : Ogre::SBF_ONE_MINUS_DEST_ALPHA;
        blend.mDestBlendFactor = step == 0 ? Ogre::SBF_SOURCE_COLOUR : Ogre::SBF_DEST_ALPHA;
        blend.mBlendChannelMask = layer ? alpha : step == 0 ? color[0] | color[1] | color[2] | alpha : color[step - 4] | alpha;
        blend.setForceTransparentRenderOrder(true);
        pass->setBlendblock(blend);
        Ogre::HlmsMacroblock macro;
        macro.mDepthCheck = layer;
        macro.mDepthWrite = false;
        macro.mCullMode = Ogre::CULL_NONE;
        pass->setMacroblock(macro);
        // Red: layers, mix. Green: layers, mix. Blue: layers, mix.
        Order(mesh, step == 0 ? 20 : layer ? 19 + 2 * step : 2 * step + 14);
      }
      _parent->AddChild(visual);
      this->passes.push_back(pass);
      this->others.push_back(material);
    }
    for (const char *file : {"solid_fragment", "picture_fragment"})
      this->Solid(file);
    auto visual = this->scene->CreateVisual();
    auto mesh = this->scene->CreateMesh(_disc);
    visual->AddGeometry(mesh);
    this->others.push_back(this->Surface(visual, 1.0f));
    Order(mesh, 30);
    _parent->AddChild(visual);
  }

  // The material for the copies of everything solid, once for plain colors and once for pictures
  private: void Solid(const std::string &_fragment)
  {
    auto material = this->scene->CreateMaterial();
    material->SetVertexShader(this->sdf->Get<std::string>("solid_vertex"));
    material->SetFragmentShader(this->sdf->Get<std::string>(_fragment));
    material->SetCastShadows(false);
    auto vs = material->VertexShaderParams(), fs = material->FragmentShaderParams();
    if (!vs || !fs)
    {
      gzerr << "The shaders for solid things under water could not be loaded." << std::endl;
      return;
    }
    (*vs)["uTime"] = 0.0f;
    (*vs)["viewproj_matrix"] = 1;
    (*vs)["camera_position"] = 1;
    (*fs)["uTime"] = 0.0f;
    (*fs)["camera_position"] = 1;
    this->Textures(vs, fs, "uCaustic uChart uBack uBend uNoise");
    // gz-rendering hands over the values when the material is on a shape.
    auto visual = this->scene->CreateVisual();
    rendering::MeshDescriptor shape;
    shape.meshName = "oceantwin_water_1";
    shape.mesh = Cubes(1);
    visual->AddGeometry(this->scene->CreateMesh(shape));
    visual->SetMaterial(material, false);
    material->PreRender();
    this->scene->DestroyVisual(visual);
    auto *pass = std::dynamic_pointer_cast<rendering::Ogre2Material>(material)->Material()->getTechnique(0u)->getPass(0);
    this->Smooth(pass);
    this->Constants(pass);
    this->passes.push_back(pass);
    this->others.push_back(material);
    this->solid.push_back(std::dynamic_pointer_cast<rendering::Ogre2Material>(material)->Material());
  }

  private: static void Constants(Ogre::Pass *_pass)
  {
    auto vertex = _pass->getVertexProgramParameters(), fragment = _pass->getFragmentProgramParameters();
    vertex->setNamedAutoConstant("world_matrix", Ogre::GpuProgramParameters::ACT_WORLD_MATRIX);
    fragment->setNamedAutoConstant("uColor", Ogre::GpuProgramParameters::ACT_CUSTOM, 71);
    fragment->setNamedAutoConstant("uFinish", Ogre::GpuProgramParameters::ACT_CUSTOM, 72);
  }

  // Gives everything solid a copy that only cameras under water see, with the light of the sea and of the lamps.
  private: void Copy()
  {
    if (this->solid.size() < 2 || this->frame % 50 != 1)
      return;
    for (unsigned int i = 0; i < this->scene->VisualCount(); ++i)
    {
      auto v = this->scene->VisualByIndex(i);
      if (!v || v->Name().rfind("ground", 0) == 0)  // the ground has a shader of its own
        continue;
      for (unsigned int k = 0; k < v->GeometryCount(); ++k)
      {
        auto shape = std::dynamic_pointer_cast<rendering::Ogre2Geometry>(v->GeometryByIndex(k));
        auto *item = shape ? dynamic_cast<Ogre::Item *>(shape->OgreObject()) : nullptr;
        if (!item || !item->getParentSceneNode() || this->copied.count(item))
          continue;
        // Glass has no copy, what is behind it is seen without it
        bool wait = false, plain = true;
        size_t glass = 0;
        for (size_t j = 0; j < item->getNumSubItems(); ++j)
        {
          auto *look = dynamic_cast<Ogre::HlmsPbsDatablock *>(item->getSubItem(j)->getDatablock());
          plain = plain && look;
          glass += look && look->getTransparency() < 0.99f;
          auto *picture = look ? look->getDiffuseTexture() : nullptr;
          wait = wait || (picture && !picture->isDataReady());
        }
        if (wait)
          continue;
        this->copied.insert(item);
        if (!plain || glass == item->getNumSubItems())
          continue;
        auto *copy = item->_getManager()->createItem(item->getMesh(), item->isStatic() ? Ogre::SCENE_STATIC : Ogre::SCENE_DYNAMIC);
        copy->setCastShadows(false);
        copy->setRenderQueueGroup(28);
        copy->setVisibilityFlags(item->getVisibilityFlags());
        copy->getUserObjectBindings().setUserAny(item->getUserObjectBindings().getUserAny());
        for (size_t j = 0; j < item->getNumSubItems(); ++j)
        {
          auto *look = static_cast<Ogre::HlmsPbsDatablock *>(item->getSubItem(j)->getDatablock());
          auto *part = copy->getSubItem(j);
          auto *picture = look->getDiffuseTexture();
          const auto color = look->getDiffuse();
          const auto light = look->getEmissive();
          const float metal = look->getWorkflow() == Ogre::HlmsPbsDatablock::MetallicWorkflow ? look->getMetalness() : 0.0f;
          part->setCustomParameter(71, Ogre::Vector4(color.x, color.y, color.z, look->getTransparency() < 0.99f ? 0.0f : 1.0f));
          part->setCustomParameter(72, Ogre::Vector4(metal, look->getRoughness(), std::max({light.x, light.y, light.z}),
                                                     picture ? static_cast<float>(picture->getInternalSliceStart()) : 0.0f));
          part->setMaterial(picture ? this->Picture(picture) : this->solid[0]);
        }
        item->getParentSceneNode()->attachObject(copy);
      }
    }
  }

  // The material for a picture
  private: Ogre::MaterialPtr Picture(Ogre::TextureGpu *_picture)
  {
    auto &material = this->pictures[_picture];
    if (material)
      return material;
    static int number = 0;
    material = this->solid[1]->clone("oceantwin_picture_" + std::to_string(number++));
    auto *pass = material->getTechnique(0u)->getPass(0);
    auto *unit = pass->createTextureUnitState();
    unit->setTexture(_picture);
    pass->getFragmentProgramParameters()->setNamedConstant("uPicture", static_cast<int>(pass->getNumTextureUnitStates()) - 1);
    this->Constants(pass);
    this->passes.push_back(pass);
    return material;
  }

  // Place and direction of the lamps that are close to a camera, 8 numbers each
  private: std::vector<float> Shine()
  {
    const size_t most = std::max(1, this->sdf->Get<int>("lamps", 1).first);
    std::vector<std::pair<double, std::array<float, 8>>> all;
    for (auto &l : this->lamps)
    {
      if (!l.visual)
        l.visual = this->Vehicle(l.vehicle);
      if (!l.visual)
        continue;
      const auto p = l.visual->WorldPose();
      const auto at = p.Pos() + p.Rot().RotateVector(l.place), to = p.Rot().RotateVector(l.direction);
      all.push_back({this->Near(at), {float(at.X()), float(at.Y()), float(at.Z()), l.strength, float(to.X()), float(to.Y()), float(to.Z()), l.width}});
    }
    return First(all, most);
  }

  // Place, course and size of the vehicles that are close to a camera, 8 numbers each
  private: std::vector<float> Shadows()
  {
    std::vector<std::pair<double, std::array<float, 8>>> all;
    for (auto &b : this->bodies)
    {
      if (!b.visual)
        b.visual = this->Vehicle(b.vehicle);
      if (!b.visual)
        continue;
      const auto p = b.visual->WorldPose();
      all.push_back({this->Near(p.Pos()), {float(p.Pos().X()), float(p.Pos().Y()), float(p.Pos().Z()), float(p.Rot().Yaw()),
                                           float(b.size.X()), float(b.size.Y()), float(b.size.Z()), 0.0f}});
    }
    return First(all, kBodies);
  }

  // Distance to the nearest camera
  private: double Near(const math::Vector3d &_at) const
  {
    double near = 1e9;
    for (unsigned int i = 0; i < this->scene->SensorCount(); ++i)
      if (auto camera = std::dynamic_pointer_cast<rendering::Camera>(this->scene->SensorByIndex(i)))
        near = std::min(near, camera->WorldPosition().Distance(_at));
    return near;
  }

  // The nearest ones, in a list that always has the same length
  private: static std::vector<float> First(std::vector<std::pair<double, std::array<float, 8>>> &_all, size_t _most)
  {
    std::stable_sort(_all.begin(), _all.end(), [](const auto &a, const auto &b) { return a.first < b.first; });
    std::vector<float> out(8 * _most, 0.0f);
    for (size_t i = 0; i < std::min(_most, _all.size()); ++i)
      std::copy(_all[i].second.begin(), _all[i].second.end(), out.begin() + 8 * i);
    return out;
  }

  private: rendering::VisualPtr Vehicle(const std::string &_name) const
  {
    return this->Find([&_name](const rendering::VisualPtr &v)
    {
      const std::string n = v->Name(), end = "::" + _name;
      return n == _name || (n.size() > end.size() && n.compare(n.size() - end.size(), end.size(), end) == 0);
    });
  }

  private: bool Start()
  {
    this->scene = rendering::sceneFromFirstRenderEngine();
    if (!this->scene || !this->scene->IsInitialized())
      return false;
    auto visual = this->Find([this](const rendering::VisualPtr &v)
    {
      if (!v->HasUserData("gazebo-entity"))
        return false;
      const auto d = v->UserData("gazebo-entity");
      if (auto *e = std::get_if<uint64_t>(&d))
        return *e == this->entity;
      if (auto *i = std::get_if<int>(&d))
        return static_cast<sim::Entity>(*i) == this->entity;
      return false;
    });
    if (!visual)
      return false;
    while (visual->GeometryCount())
      visual->RemoveGeometryByIndex(0);
    rendering::MeshDescriptor shape;
    shape.meshName = "oceantwin_sea_disc";
    shape.mesh = Disc();
    visual->AddGeometry(this->scene->CreateMesh(shape));

    this->material = this->Surface(visual, 0.0f);
    if (!this->material)
      return false;
    this->Underwater(visual, shape);
    this->Sky();
    this->Spray(visual);
    this->ready = true;
    return true;
  }

  // Gazebo has one fixed sky. This puts the sky of the scenario in its place.
  private: void Sky()
  {
    const auto file = this->sdf->Get<std::string>("sky", "").first;
    if (file.empty())
      return;
    const std::string name = "Default/skybox";
    auto sky = this->scene->Material(name);
    if (!sky)
      sky = this->scene->CreateMaterial(name);
    sky->SetEnvironmentMap(file);
    this->scene->SetSkyEnabled(false);
    this->scene->SetSkyEnabled(true);
  }

  // Paint and glass reflect the sky of the scenario.
  private: void Reflect()
  {
    const auto file = this->sdf->Get<std::string>("mirror", "").first;
    if (file.empty() || this->frame++ % 50 || this->frame > 1000)
      return;
    for (unsigned int i = 0; i < this->scene->VisualCount(); ++i)
    {
      auto v = this->scene->VisualByIndex(i);
      for (unsigned int k = 0; v && k < v->GeometryCount(); ++k)
      {
        auto mesh = std::dynamic_pointer_cast<rendering::Mesh>(v->GeometryByIndex(k));
        for (unsigned int j = 0; mesh && j < mesh->SubMeshCount(); ++j)
        {
          auto m = mesh->SubMeshByIndex(j)->Material();
          if (m && m != this->material && m->FragmentShader().empty() && m->EnvironmentMap().empty())
            m->SetEnvironmentMap(file);
        }
      }
    }
  }

  // Position, speed and track of the ships, from the visuals in the scene.
  private: void Follow(double _t)
  {
    for (auto &s : this->ships)
    {
      if (!s.visual)
        s.visual = this->Vehicle(s.name);
      if (!s.visual)
        continue;
      const auto p = s.visual->WorldPose();
      const double dt = _t - s.time;
      if (dt < 0.0 || s.time < 0.0)
      {
        s.track.clear();
        s.speed = 0.0;
      }
      else if (dt < 0.02)
        continue;
      else
      {
        const double v = std::hypot(p.X() - s.x, p.Y() - s.y) / dt;
        s.speed += (1.0 - std::exp(-dt / 0.5)) * (std::min(v, 30.0) - s.speed);
      }
      s.x = p.X();
      s.y = p.Y();
      s.yaw = p.Yaw();
      s.time = _t;
      // The track begins at the stern.
      const double back = 0.5 * s.length, x = s.x - back * std::cos(s.yaw), y = s.y - back * std::sin(s.yaw);
      const double step = std::max(0.35 * s.length, 1.0);
      if (s.track.empty() || std::hypot(x - s.track.front()[0], y - s.track.front()[1]) > step)
        s.track.push_front({x, y, _t});
      while (s.track.size() > kTrack - 1)
        s.track.pop_back();
    }
  }

  // The arrays in the shaders are never empty.
  private: uint32_t Count() const { return std::max<uint32_t>(1, this->ships.size()); }

  private: void Draw()
  {
    if (this->failed || (!this->ready && !this->Start()))
      return;
    double t;
    std::vector<float> wake;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      t = this->time;
      wake = this->wakes;
    }
    if (wake.size() < kWake * this->Count())
      wake.resize(kWake * this->Count(), 0.0f);
    std::vector<float> hull(16 * this->Count()), wave(4 * kRows * this->Count()), splashes(32 * this->Count());
    for (uint32_t i = 0; i < this->Count(); ++i)
    {
      float *from = wake.data() + kWake * i;
      const float since = std::clamp(static_cast<float>(t) - from[15], -0.3f, 0.3f);
      from[0] += from[12] * since;
      from[1] += from[13] * since;
      if (i < this->ships.size())
      {
        auto &splash = this->ships[i].splash;
        if (!splash.empty() && splash.front()[0] > from[15])
          splash.clear();
        if (splash.empty() || splash.front()[0] < from[15])
          splash.push_front({from[15], from[14]});
        while (splash.size() > 200)
          splash.pop_back();
        size_t j = 0;
        for (int k = 0; k < 32; ++k)  // the highest speed in every 0.1 s
        {
          float &most = splashes[32 * i + k];
          for (; j < splash.size() && splash[j][0] > t - 0.1 * (k + 1); ++j)
            most = std::max(most, splash[j][1]);
        }
      }
      std::copy(from, from + 16, hull.begin() + 16 * i);
      std::copy(from + 16, from + kWake, wave.begin() + 4 * kRows * i);
    }
    this->Follow(t);
    this->Reflect();
    this->Copy();
    this->Decks(wake, t);
    const std::vector<float> shine = this->Shine(), shadows = this->Shadows();
    std::vector<float> ship(8 * this->Count(), 0.0f), track(3 * this->Count() * kTrack, 0.0f);
    for (size_t i = 0; i < this->ships.size(); ++i)
    {
      const Ship &s = this->ships[i];
      const float values[8] = {float(s.x), float(s.y), float(s.yaw), s.time < 0.0 ? 0.0f : float(s.speed),
                               s.length, s.beam, s.draft, s.offset};
      std::copy(values, values + 8, ship.begin() + 8 * i);
      float *at = track.data() + 3 * kTrack * i;
      const double back = 0.5 * s.length;
      std::array<double, 3> last{s.x - back * std::cos(s.yaw), s.y - back * std::sin(s.yaw), t};
      for (int k = 0; k < kTrack; ++k)
      {
        if (k > 0 && k - 1 < int(s.track.size()))
          last = s.track[k - 1];
        at[3 * k] = float(last[0]);
        at[3 * k + 1] = float(last[1]);
        at[3 * k + 2] = float(t - last[2]);  // age
      }
    }
    // The fine part of the disc stays below the camera.
    float center[2] = {float(this->center.X()), float(this->center.Y())};
    for (unsigned int i = 0; i < this->scene->SensorCount(); ++i)
      if (auto camera = std::dynamic_pointer_cast<rendering::Camera>(this->scene->SensorByIndex(i)))
      {
        const auto p = camera->WorldPose();
        const double ahead = std::clamp(0.5 * std::abs(p.Pos().Z()), 0.0, 200.0);
        const auto d = p.Rot().RotateVector(math::Vector3d::UnitX);
        center[0] = float(p.Pos().X() + ahead * d.X());
        center[1] = float(p.Pos().Y() + ahead * d.Y());
        break;
      }
    // Rows that turn a point of the world into the axes of each ship: forward, port, up
    std::vector<float> axes(12 * this->Count(), 0.0f);
    for (size_t i = 0; i < this->ships.size(); ++i)
      if (this->ships[i].visual)
      {
        const auto p = this->ships[i].visual->WorldPose();
        const math::Vector3d unit[3] = {math::Vector3d::UnitX, math::Vector3d::UnitY, math::Vector3d::UnitZ};
        for (int k = 0; k < 3; ++k)
        {
          const auto d = p.Rot().RotateVector(unit[k]);
          const float row[4] = {float(d.X()), float(d.Y()), float(d.Z()), float(-d.Dot(p.Pos()))};
          std::copy(row, row + 4, axes.begin() + 12 * i + 4 * k);
        }
      }
    for (auto *pass : this->passes)
      for (auto params : {pass->getVertexProgramParameters(), pass->getFragmentProgramParameters()})
      {
        params->setIgnoreMissingParams(true);  // not every shader needs everything
        params->setNamedConstant("uTime", static_cast<Ogre::Real>(t));
        params->setNamedConstant("uShip", ship.data(), ship.size(), 1);
        params->setNamedConstant("uHull", hull.data(), 4 * this->Count(), 4);
        params->setNamedConstant("uWave", wave.data(), kRows * this->Count(), 4);
        params->setNamedConstant("uAxes", axes.data(), 3 * this->Count(), 4);
        params->setNamedConstant("uCenter", center, 2, 1);
        params->setNamedConstant("uLamp", shine.data(), shine.size() / 4, 4);
        params->setNamedConstant("uBody", shadows.data(), shadows.size() / 4, 4);
        params->setNamedConstant("uTrack", track.data(), track.size(), 1);
      }
    if (this->sprayPass)
    {
      auto params = this->sprayPass->getVertexProgramParameters();
      params->setIgnoreMissingParams(true);
      params->setNamedConstant("uTime", static_cast<Ogre::Real>(t));
      params->setNamedConstant("uShip", ship.data(), ship.size(), 1);
      params->setNamedConstant("uHull", hull.data(), 4 * this->Count(), 4);
      params->setNamedConstant("uSplash", splashes.data(), 8 * this->Count(), 4);
    }
  }

  private: sim::Entity entity{sim::kNullEntity};
  private: sdf::ElementPtr sdf;
  private: common::ConnectionPtr connection, end;
  private: std::mutex mutex;
  private: double time{0.0};
  private: std::vector<float> wakes;
  private: transport::Node node;
  private: rendering::ScenePtr scene;
  private: rendering::MaterialPtr sprayMaterial;
  private: Ogre::Pass *sprayPass{nullptr};
  private: rendering::MaterialPtr material;
  private: std::vector<rendering::MaterialPtr> others;  // of the parts that only cameras under water see
  private: std::vector<Ogre::Pass *> passes;
  private: std::vector<Lamp> lamps;
  private: std::vector<Body> bodies;
  private: std::vector<Ogre::MaterialPtr> solid;  // plain colors, pictures
  private: std::map<Ogre::TextureGpu *, Ogre::MaterialPtr> pictures;
  private: std::set<Ogre::Item *> copied;
  private: math::Vector2d center;
  private: std::vector<Ship> ships;
  private: std::vector<Deck> decks;
  private: unsigned int frame{0};
  private: bool ready{false}, failed{false};
};
}

GZ_ADD_PLUGIN(oceantwin::Sea, gz::sim::System, oceantwin::Sea::ISystemConfigure, oceantwin::Sea::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(oceantwin::Sea, "oceantwin::Sea")
