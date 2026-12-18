// Tahap 7 (G2): plugin sistem *world* Gazebo Harmonic untuk gripper dan konveyor terjadwal.
//
// Semua kejadian dijadwalkan pada WAKTU SIMULASI dan dieksekusi pada langkah fisika pertama
// dengan simTime >= t (PreUpdate, sebelum fisika langkah itu), sehingga run dapat diulang bit
// demi bit. Tidak ada perintah lewat topik saat run berjalan.
//
//   lekat : buat sendi fixed (komponen DetachableJoint, sama dengan plugin bawaan) antara link
//           lengan dan link objek, HANYA bila syarat terpenuhi pada langkah itu:
//             jarak titik alat ke titik cengkeram objek <= tol_jarak,
//             |qd| tiap sendi lengan <= tol_qd,
//             geser horizontal objek dari posisi harapan (x, y) <= tol_geser,
//             kemiringan objek dari tegak <= tol_miring.
//           Bila gagal: tidak lekat, tanpa coba ulang (aturan rancangan tahap 7).
//   lepas : hapus sendi (tanpa syarat).
//   gerak : konveyor, objek diberi perintah kecepatan world (vx, vy) setiap langkah pada [t, t_akhir)
//           (diubah ke frame model, karena LinearVelocityCmd berada di frame model), menuju
//           target perpindahan v (t_akhir - t) dengan umpan balik posisi per langkah; baris
//           kejadian 'gerak' mencatat waktu selesai dan sisa jarak (kolom jarak);
//           pada langkah t_akhir kecepatan diperintah nol satu langkah, lalu perintah dilepas.
//
// Tambahan mode produksi (FASE 2; tidak dipakai mode lama, jadi mode lama tidak berubah):
//   pindah    : teleport objek (pose world x, y, z, yaw; Model::SetWorldPoseCmd) bila tidak terlekat,
//               untuk kolam kubus yang didaur ulang.
//   cek_letak : catat jarak horizontal dan |dz| objek ke (x, y, z) harapan; berhasil bila
//               <= tol_letak_xy dan <= tol_letak_z (deteksi gagal letak saat run).
//   berkas_perintah (opsional; hanya bila parameter diberikan): berkas teks yang ditambah runner, dibaca
//               tiap 10 langkah (baris lengkap saja), isi sama dengan topik di bawah.
//   topik_perintah (opsional, gz-transport, gz.msgs.StringMsg; hanya bila parameter diberikan):
//               "batal <t>"  : kejadian yang belum mulai dengan t_jadwal >= t dibatalkan;
//               "tambah <jenis> <objek> <t> <t_akhir> <vx> <vy> <x> <y> <z> <yaw>" : kejadian baru.
//               Perintah diterapkan di awal PreUpdate berikutnya dan dicatat (berhasil = 0 bila
//               terlambat, yaitu waktu jadwal sudah lewat).
//
// Keluaran (teks, ditulis per baris): berkas kejadian (satu baris per kejadian beserta nilai
// syaratnya) dan berkas pose (titik alat, orientasi link lengan, pose tiap objek setiap
// `pose_setiap` langkah).
#include <gz/msgs/Utility.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace lengan_gripper
{
using gz::sim::Entity;
using gz::sim::EntityComponentManager;
using gz::sim::kNullEntity;

struct Kejadian
{
  std::string jenis;     // lekat, lepas, gerak
  std::string objek;
  double t{0.0};
  double t_akhir{0.0};   // gerak
  double vx{0.0}, vy{0.0};
  double x{0.0}, y{0.0};  // lekat: posisi horizontal harapan objek
  double z{0.0}, yaw{0.0};  // pindah / cek_letak (mode produksi)
  bool selesai{false};
  bool aktif{false};      // gerak sedang berjalan
  bool henti{false};      // gerak: langkah perintah nol sudah dikirim
  gz::math::Vector3d target;  // gerak: posisi akhir = posisi awal + v (t_akhir - t)
  double sisa_akhir{0.0}, t_selesai{0.0};
};

struct Objek
{
  Entity model{kNullEntity};
  Entity link{kNullEntity};
  Entity sendi{kNullEntity};   // detachable joint saat terpasang
};

class GripperTerjadwal : public gz::sim::System,
                         public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const Entity &, const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &, gz::sim::EventManager &) override
  {
    auto e = _sdf->Clone();
    robot_ = e->Get<std::string>("robot", "lengan").first;
    link_ = e->Get<std::string>("link", "link3").first;
    titik_alat_ = e->Get<gz::math::Vector3d>("titik_alat", gz::math::Vector3d(0.15, 0, 0)).first;
    tinggi_ = e->Get<double>("tinggi_cengkeram", 0.025).first;
    tol_jarak_ = e->Get<double>("tol_jarak", 1e-3).first;
    tol_qd_ = e->Get<double>("tol_qd", 0.01).first;
    tol_geser_ = e->Get<double>("tol_geser", 1e-3).first;
    tol_miring_ = e->Get<double>("tol_miring", 0.0174533).first;
    pose_setiap_ = e->Get<int>("pose_setiap", 1).first;
    tol_letak_xy_ = e->Get<double>("tol_letak_xy", INFINITY).first;
    tol_letak_z_ = e->Get<double>("tol_letak_z", INFINITY).first;
    berkas_perintah_ = e->Get<std::string>("berkas_perintah", "").first;
    auto topik = e->Get<std::string>("topik_perintah", "").first;
    if (!topik.empty())
      node_.Subscribe(topik, &GripperTerjadwal::terima_perintah, this);
    std::istringstream ss(e->Get<std::string>("sendi", "joint1 joint2 joint3").first);
    for (std::string s; ss >> s;) nama_sendi_.push_back(s);
    for (auto o = e->FindElement("objek"); o; o = o->GetNextElement("objek"))
      nama_objek_.push_back(o->Get<std::string>("nama"));
    for (auto k = e->FindElement("kejadian"); k; k = k->GetNextElement("kejadian")) {
      Kejadian kj;
      kj.jenis = k->Get<std::string>("jenis");
      kj.objek = k->Get<std::string>("objek");
      kj.t = k->Get<double>("t");
      kj.t_akhir = k->Get<double>("t_akhir", kj.t).first;
      kj.vx = k->Get<double>("vx", 0.0).first;
      kj.vy = k->Get<double>("vy", 0.0).first;
      kj.x = k->Get<double>("x", 0.0).first;
      kj.y = k->Get<double>("y", 0.0).first;
      kj.z = k->Get<double>("z", 0.0).first;
      kj.yaw = k->Get<double>("yaw", 0.0).first;
      kejadian_.push_back(kj);
    }
    // urutan stabil: waktu, lalu urutan di SDF
    std::stable_sort(kejadian_.begin(), kejadian_.end(),
                     [](const Kejadian &a, const Kejadian &b) { return a.t < b.t; });
    auto bk = e->Get<std::string>("berkas_kejadian", "").first;
    auto bp = e->Get<std::string>("berkas_pose", "").first;
    if (!bk.empty()) {
      f_kejadian_.open(bk);
      f_kejadian_ << "jenis,objek,t_jadwal,t_sim,iterasi,berhasil,jarak,qd_maks,geser,miring\n";
    }
    if (!bp.empty()) {
      f_pose_.open(bp);
      f_pose_ << "t_sim,iterasi,alat_x,alat_y,alat_z,l3_qw,l3_qx,l3_qy,l3_qz";
      for (auto &n : nama_objek_)
        f_pose_ << "," << n << "_x," << n << "_y," << n << "_z," << n << "_qw," << n << "_qx,"
                << n << "_qy," << n << "_qz," << n << "_lekat";
      f_pose_ << "\n";
    }
    f_kejadian_ << std::setprecision(17);
    f_pose_ << std::setprecision(12);
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    if (_info.paused) return;
    const double t = std::chrono::duration<double>(_info.simTime).count();
    const double dt = std::chrono::duration<double>(_info.dt).count();
    if (!siap(_ecm)) return;
    if (!berkas_perintah_.empty() && _info.iterations % 10 == 0) baca_berkas_perintah();
    terapkan_perintah(t, _info.iterations);
    for (auto &k : kejadian_) {
      if (k.selesai) continue;
      if (k.jenis == "gerak") { gerak(k, t, dt, _ecm); continue; }
      if (t + 1e-9 < k.t) continue;
      k.selesai = true;
      if (k.jenis == "lekat") lekat(k, t, _info.iterations, _ecm);
      else if (k.jenis == "lepas") lepas(k, t, _info.iterations, _ecm);
      else if (k.jenis == "pindah") pindah(k, t, _info.iterations, _ecm);
      else if (k.jenis == "cek_letak") cek_letak(k, t, _info.iterations, _ecm);
    }
    if (f_pose_.is_open() && (_info.iterations % static_cast<uint64_t>(pose_setiap_) == 0))
      tulis_pose(t, _info.iterations, _ecm);
  }

private:
  // ---------------------------------------------------------------- mode produksi
  void terima_perintah(const gz::msgs::StringMsg &m)
  {
    std::lock_guard<std::mutex> kunci(mutex_);
    antrian_.push_back(m.data());
  }

  void baca_berkas_perintah()
  {
    if (!f_perintah_.is_open()) {
      f_perintah_.open(berkas_perintah_);
      if (!f_perintah_.is_open()) return;
    }
    std::string baris;
    while (true) {
      std::streampos pos = f_perintah_.tellg();
      if (!std::getline(f_perintah_, baris) || f_perintah_.eof()) {
        // akhir berkas atau baris belum lengkap (tanpa '\n'): kembali ke awal baris, coba lagi nanti
        f_perintah_.clear();
        f_perintah_.seekg(pos);
        break;
      }
      std::lock_guard<std::mutex> kunci(mutex_);
      antrian_.push_back(baris);
    }
  }

  void terapkan_perintah(double t, uint64_t it)
  {
    std::vector<std::string> daftar;
    {
      std::lock_guard<std::mutex> kunci(mutex_);
      daftar.swap(antrian_);
    }
    bool tambah_ada = false;
    for (auto &baris : daftar) {
      std::istringstream ss(baris);
      std::string perintah;
      ss >> perintah;
      if (perintah == "batal") {
        double tb = NAN;
        ss >> tb;
        int n = 0;
        for (auto &k : kejadian_)
          if (!k.selesai && !k.aktif && k.t >= tb - 1e-9) { k.selesai = true; ++n; }
        if (f_kejadian_.is_open())
          f_kejadian_ << "batal,-," << tb << "," << t << "," << it << "," << (tb >= t ? 1 : 0) << "," << n
                      << ",nan,nan,nan" << std::endl;
      } else if (perintah == "tambah") {
        Kejadian kj;
        ss >> kj.jenis >> kj.objek >> kj.t >> kj.t_akhir >> kj.vx >> kj.vy >> kj.x >> kj.y >> kj.z >> kj.yaw;
        bool ok = !ss.fail() && objek_.count(kj.objek) && kj.t >= t;
        if (!ss.fail()) { kejadian_.push_back(kj); tambah_ada = true; }
        if (f_kejadian_.is_open())
          f_kejadian_ << "tambah_" << kj.jenis << "," << kj.objek << "," << kj.t << "," << t << "," << it << ","
                      << (ok ? 1 : 0) << ",nan,nan,nan,nan" << std::endl;
      }
    }
    if (tambah_ada)
      std::stable_sort(kejadian_.begin(), kejadian_.end(),
                       [](const Kejadian &a, const Kejadian &b) { return a.t < b.t; });
  }

  void pindah(Kejadian &k, double t, uint64_t it, EntityComponentManager &_ecm)
  {
    auto it_o = objek_.find(k.objek);
    bool ok = it_o != objek_.end() && it_o->second.sendi == kNullEntity;
    if (ok) {
      gz::sim::Model(it_o->second.model)
          .SetWorldPoseCmd(_ecm, gz::math::Pose3d(k.x, k.y, k.z, 0.0, 0.0, k.yaw));
      _ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(it_o->second.model);
      _ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(it_o->second.model);
    }
    catat(k, t, it, ok, NAN, NAN, NAN, NAN);
  }

  void cek_letak(Kejadian &k, double t, uint64_t it, EntityComponentManager &_ecm)
  {
    auto it_o = objek_.find(k.objek);
    if (it_o == objek_.end()) { catat(k, t, it, false, NAN, NAN, NAN, NAN); return; }
    auto po = gz::sim::worldPose(it_o->second.link, _ecm);
    double xy = std::hypot(po.Pos().X() - k.x, po.Pos().Y() - k.y);
    double dz = std::abs(po.Pos().Z() - k.z);
    auto sumbu_z = po.Rot().RotateVector(gz::math::Vector3d::UnitZ);
    double miring = std::acos(std::clamp(sumbu_z.Z(), -1.0, 1.0));
    bool ok = it_o->second.sendi == kNullEntity && xy <= tol_letak_xy_ && dz <= tol_letak_z_;
    catat(k, t, it, ok, xy, NAN, dz, miring);
  }

  bool siap(EntityComponentManager &_ecm)
  {
    if (link_lengan_ != kNullEntity && objek_.size() == nama_objek_.size()) return true;
    if (link_lengan_ == kNullEntity) {
      Entity m = _ecm.EntityByComponents(gz::sim::components::Name(robot_),
                                         gz::sim::components::Model());
      if (m == kNullEntity) return false;
      gz::sim::Model model(m);
      Entity l = model.LinkByName(_ecm, link_);
      if (l == kNullEntity) return false;
      for (auto &n : nama_sendi_) {
        Entity j = model.JointByName(_ecm, n);
        if (j == kNullEntity) return false;
        gz::sim::Joint(j).EnableVelocityCheck(_ecm, true);
        sendi_.push_back(j);
      }
      link_lengan_ = l;
    }
    for (auto &n : nama_objek_) {
      if (objek_.count(n)) continue;
      Entity m = _ecm.EntityByComponents(gz::sim::components::Name(n), gz::sim::components::Model());
      if (m == kNullEntity) return false;
      auto links = gz::sim::Model(m).Links(_ecm);
      if (links.empty()) return false;
      objek_[n] = Objek{m, links.front(), kNullEntity};
    }
    return true;
  }

  gz::math::Vector3d titik_alat(EntityComponentManager &_ecm)
  {
    auto p = gz::sim::worldPose(link_lengan_, _ecm);
    return p.Pos() + p.Rot().RotateVector(titik_alat_);
  }

  void lekat(Kejadian &k, double t, uint64_t it, EntityComponentManager &_ecm)
  {
    auto it_o = objek_.find(k.objek);
    if (it_o == objek_.end()) { catat(k, t, it, false, NAN, NAN, NAN, NAN); return; }
    auto &o = it_o->second;
    auto po = gz::sim::worldPose(o.link, _ecm);
    auto cengkeram = po.Pos() + gz::math::Vector3d(0, 0, tinggi_);
    double jarak = (titik_alat(_ecm) - cengkeram).Length();
    double qd = 0.0;
    for (auto j : sendi_) {
      auto v = gz::sim::Joint(j).Velocity(_ecm);
      qd = std::max(qd, (v && !v->empty()) ? std::abs(v->front()) : INFINITY);
    }
    double geser = std::hypot(po.Pos().X() - k.x, po.Pos().Y() - k.y);
    auto sumbu_z = po.Rot().RotateVector(gz::math::Vector3d::UnitZ);
    double miring = std::acos(std::clamp(sumbu_z.Z(), -1.0, 1.0));
    bool ok = o.sendi == kNullEntity && jarak <= tol_jarak_ && qd <= tol_qd_ && geser <= tol_geser_ &&
              miring <= tol_miring_;
    if (ok) {
      o.sendi = _ecm.CreateEntity();
      _ecm.CreateComponent(o.sendi, gz::sim::components::DetachableJoint(
                                         {link_lengan_, o.link, "fixed"}));
    }
    catat(k, t, it, ok, jarak, qd, geser, miring);
  }

  void lepas(Kejadian &k, double t, uint64_t it, EntityComponentManager &_ecm)
  {
    auto it_o = objek_.find(k.objek);
    bool ok = it_o != objek_.end() && it_o->second.sendi != kNullEntity;
    if (ok) {
      _ecm.RequestRemoveEntity(it_o->second.sendi);
      it_o->second.sendi = kNullEntity;
    }
    catat(k, t, it, ok, NAN, NAN, NAN, NAN);
  }

  void gerak(Kejadian &k, double t, double dt, EntityComponentManager &_ecm)
  {
    // Sabuk: objek dibawa ke target perpindahan v (t_akhir - t) dengan kecepatan maks |v|.
    // Perintah tiap langkah = min(|v|, sisa/dt) ke arah target (umpan balik posisi), karena
    // gesekan dengan permukaan mengurangi kecepatan ~mu g dt per langkah; selesai bila sisa
    // < 1e-5 m atau t > t_akhir + 1 s, lalu satu langkah perintah nol dan perintah dilepas.
    auto it_o = objek_.find(k.objek);
    if (it_o == objek_.end() || t + 1e-9 < k.t) return;
    Entity m = it_o->second.model;
    auto pose = gz::sim::worldPose(m, _ecm);
    if (!k.aktif) {
      k.target = pose.Pos() + gz::math::Vector3d(k.vx, k.vy, 0.0) * (k.t_akhir - k.t);
      k.aktif = true;
    }
    gz::math::Vector3d sisa = k.target - pose.Pos();
    sisa.Z(0.0);
    const double laju = std::hypot(k.vx, k.vy);
    if (!k.henti && sisa.Length() > 1e-5 && t < k.t_akhir + 1.0) {
      gz::math::Vector3d v = sisa / dt;
      if (v.Length() > laju) v = v.Normalized() * laju;
      // LinearVelocityCmd di frame MODEL: kecepatan world diputar balik dengan orientasi model
      atur_kecepatan(m, pose.Rot().RotateVectorReverse(v), _ecm);
    } else if (!k.henti) {
      atur_kecepatan(m, gz::math::Vector3d::Zero, _ecm);   // satu langkah perintah nol
      k.henti = true;
      k.sisa_akhir = sisa.Length();
      k.t_selesai = t;
    } else {
      _ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(m);
      _ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(m);
      k.selesai = true;
      if (f_kejadian_.is_open())
        f_kejadian_ << "gerak," << k.objek << "," << k.t << "," << k.t_selesai << ",0,1," << k.sisa_akhir
                    << ",nan,nan,nan" << std::endl;
    }
  }

  static void atur_kecepatan(Entity m, const gz::math::Vector3d &v, EntityComponentManager &_ecm)
  {
    if (!_ecm.Component<gz::sim::components::LinearVelocityCmd>(m))
      _ecm.CreateComponent(m, gz::sim::components::LinearVelocityCmd(v));
    else
      _ecm.SetComponentData<gz::sim::components::LinearVelocityCmd>(m, v);
    if (!_ecm.Component<gz::sim::components::AngularVelocityCmd>(m))
      _ecm.CreateComponent(m, gz::sim::components::AngularVelocityCmd(gz::math::Vector3d::Zero));
    else
      _ecm.SetComponentData<gz::sim::components::AngularVelocityCmd>(m, gz::math::Vector3d::Zero);
  }

  void catat(const Kejadian &k, double t, uint64_t it, bool ok, double jarak, double qd,
             double geser, double miring)
  {
    if (!f_kejadian_.is_open()) return;
    f_kejadian_ << k.jenis << "," << k.objek << "," << k.t << "," << t << "," << it << ","
                << (ok ? 1 : 0) << "," << jarak << "," << qd << "," << geser << "," << miring
                << std::endl;
  }

  void tulis_pose(double t, uint64_t it, EntityComponentManager &_ecm)
  {
    auto a = titik_alat(_ecm);
    auto r = gz::sim::worldPose(link_lengan_, _ecm).Rot();
    f_pose_ << t << "," << it << "," << a.X() << "," << a.Y() << "," << a.Z() << "," << r.W() << ","
            << r.X() << "," << r.Y() << "," << r.Z();
    for (auto &n : nama_objek_) {
      auto &o = objek_[n];
      auto p = gz::sim::worldPose(o.link, _ecm);
      f_pose_ << "," << p.Pos().X() << "," << p.Pos().Y() << "," << p.Pos().Z() << ","
              << p.Rot().W() << "," << p.Rot().X() << "," << p.Rot().Y() << "," << p.Rot().Z()
              << "," << (o.sendi != kNullEntity ? 1 : 0);
    }
    f_pose_ << "\n";
    if (++baris_ % 500 == 0) f_pose_.flush();
  }

  std::string robot_, link_;
  gz::math::Vector3d titik_alat_;
  double tinggi_{0}, tol_jarak_{0}, tol_qd_{0}, tol_geser_{0}, tol_miring_{0};
  int pose_setiap_{1};
  double tol_letak_xy_{INFINITY}, tol_letak_z_{INFINITY};
  gz::transport::Node node_;
  std::string berkas_perintah_;
  std::ifstream f_perintah_;
  std::mutex mutex_;
  std::vector<std::string> antrian_;
  std::vector<std::string> nama_sendi_, nama_objek_;
  std::vector<Kejadian> kejadian_;
  Entity link_lengan_{kNullEntity};
  std::vector<Entity> sendi_;
  std::map<std::string, Objek> objek_;
  std::ofstream f_kejadian_, f_pose_;
  uint64_t baris_{0};
};
}  // namespace lengan_gripper

GZ_ADD_PLUGIN(lengan_gripper::GripperTerjadwal, gz::sim::System,
              lengan_gripper::GripperTerjadwal::ISystemConfigure,
              lengan_gripper::GripperTerjadwal::ISystemPreUpdate)
