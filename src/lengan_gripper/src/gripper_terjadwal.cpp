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
//   putar     : meja putar stasiun (poles visual4 E1, hanya mode produksi): objek diputar di tempat
//               ke yaw world `yaw` dengan laju maks `vx` rad/s (perintah kecepatan sudut tiap langkah,
//               umpan balik yaw, kecepatan linear nol); mulai pada t SETELAH gerak objek itu selesai,
//               lalu satu langkah perintah nol dan perintah dilepas; dicatat seperti gerak.
//   lampu     : (poles visual4 E2) ubah keadaan lampu tumpuk: objek = "menara", x = 0 hijau / 1 kuning /
//               2 merah (dijadwalkan perencana dari segmen rencana; berhenti bersih menambah merah).
//               Mode panel (H8): objek = "estop", x = 1 nyala / 0 padam (visual <estop> di <sel_aktif>).
//   sel_aktif (opsional, elemen <sel_aktif>; hanya mode --terus): indikator dan sabuk bergerak, HANYA
//               tampilan (material visual lewat komponen VisualCmd; model rusuk sabuk tanpa collision dan
//               tanpa gravitasi digerakkan dengan perintah kecepatan). Laju sabuk = perintah kecepatan
//               `gerak` objek yang sedang berada di sabuk itu (sumber yang sama dengan sabuk fisik).
//               Lampu portal: hijau bila sabuk berjalan; LED sensor stasiun ambil: hijau bila kubus
//               berhenti di stasiun; pad ambil terang bila kubus siap (diam, tidak diputar); pad taruh
//               terang bila objek terlekat berada di atas stasiun itu (lengan menaruh).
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
#include <gz/sim/components/Visual.hh>
#include <gz/sim/components/VisualCmd.hh>
#include <gz/msgs/visual.pb.h>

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
  gz::math::Vector3d v_perintah;  // gerak: perintah kecepatan world langkah ini (untuk sabuk bergerak)
  double yaw0{0.0}, t0{0.0};      // putar: yaw dan waktu saat mulai
  bool v_ada{false};
  double sisa_akhir{0.0}, t_selesai{0.0};
  bool geser_lanjut{false};  // mode panel: kejadian konveyor yang sudah ada saat jeda (digeser saat lanjut)
};

struct SabukAktif
{
  std::string nama, jenis;         // jenis: masuk | keluar
  double x0{0}, x1{0}, y{0}, lebar{0};
  double sx{0}, sy{0};             // stasiun
  std::string garis;               // model rusuk (kosong: tanpa sabuk bergerak)
  double periode{0}, x_dasar{0};
  std::string lampu_hijau, lampu_merah, led, pad;
  gz::math::Color warna_pad;
  Entity m_garis{kNullEntity};
  double v{0.0};                   // laju sabuk langkah ini (m/s, arah x)
  int jalan{-1}, deteksi{-1}, pad_terang{-1};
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
    if (e->HasElement("sel_aktif")) baca_sel(e->GetElement("sel_aktif"));
    auto bv = e->Get<std::string>("berkas_visual", "").first;
    if (!bv.empty()) {
      f_visual_.open(bv);
      f_visual_ << "t_sim,nama,nyala,r,g,b\n" << std::setprecision(12);
    }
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
      for (auto &sb : sabuk_)            // sel aktif: posisi x model rusuk sabuk (cek E3)
        if (!sb.garis.empty()) f_pose_ << ",garis_" << sb.nama << "_x";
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
    t_sekarang_ = t;
    if (!tertunda_.empty()) terapkan_tertunda(t, _info.iterations);
    for (auto &k : kejadian_) {
      if (k.selesai) continue;
      if (beku_ && konveyor(k)) { tahan_beku(k, _ecm); continue; }   // mode panel: konveyor beku
      if (k.jenis == "gerak") { gerak(k, t, dt, _ecm); continue; }
      if (k.jenis == "putar") { putar(k, t, dt, _ecm); continue; }
      if (t + 1e-9 < k.t) continue;
      k.selesai = true;
      if (k.jenis == "lekat") lekat(k, t, _info.iterations, _ecm);
      else if (k.jenis == "lepas") lepas(k, t, _info.iterations, _ecm);
      else if (k.jenis == "pindah") pindah(k, t, _info.iterations, _ecm);
      else if (k.jenis == "cek_letak") cek_letak(k, t, _info.iterations, _ecm);
      else if (k.jenis == "lampu") {
        if (k.objek == "estop") estop_nyala_ = k.x > 0.5;     // mode panel (H8): tombol E-stop berkedip
        else menara_ = static_cast<int>(std::lround(k.x));
        catat(k, t, _info.iterations, true, k.x, NAN, NAN, NAN);
      }
    }
    if (sel_aktif_) perbarui_sel(t, _info.iterations, _ecm);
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
      } else if (perintah == "jeda" || perintah == "lanjut") {
        // mode panel: beku / lanjut konveyor pada waktu simulasi tb (atau segera bila sudah lewat)
        double tb = NAN;
        ss >> tb;
        if (!ss.fail()) tertunda_.emplace_back(perintah, tb);
      } else if (perintah == "batal_pilih") {
        // mode panel: batalkan kejadian belum mulai dengan jenis dan objek tertentu ("*" = semua), t >= tb
        std::string jenis, objek;
        double tb = NAN;
        ss >> jenis >> objek >> tb;
        int n = 0;
        if (!ss.fail())
          for (auto &k : kejadian_)
            if (!k.selesai && !k.aktif && k.t >= tb - 1e-9 && (jenis == "*" || k.jenis == jenis) &&
                (objek == "*" || k.objek == objek)) { k.selesai = true; ++n; }
        if (f_kejadian_.is_open())
          f_kejadian_ << "batal_pilih," << jenis << ":" << objek << "," << tb << "," << t << "," << it << ","
                      << (ss.fail() ? 0 : 1) << "," << n << ",nan,nan,nan" << std::endl;
      } else if (perintah == "tambah") {
        Kejadian kj;
        ss >> kj.jenis >> kj.objek >> kj.t >> kj.t_akhir >> kj.vx >> kj.vy >> kj.x >> kj.y >> kj.z >> kj.yaw;
        bool ok = !ss.fail() && (objek_.count(kj.objek) || kj.jenis == "lampu") && kj.t >= t;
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

  // ---------------------------------------------------------------- mode panel: beku konveyor
  static bool konveyor(const Kejadian &k)
  {
    return k.jenis == "gerak" || k.jenis == "putar" || k.jenis == "pindah";
  }

  void tahan_beku(Kejadian &k, EntityComponentManager &_ecm)
  {
    // kejadian konveyor yang belum mulai ditunda; yang aktif ditahan dengan perintah kecepatan nol
    if (!k.aktif) return;
    auto it_o = objek_.find(k.objek);
    if (it_o == objek_.end()) return;
    atur_kecepatan(it_o->second.model, gz::math::Vector3d::Zero, _ecm);
    k.v_ada = false;
  }

  void terapkan_tertunda(double t, uint64_t it)
  {
    size_t i = 0;
    for (; i < tertunda_.size() && t + 1e-9 >= tertunda_[i].second; ++i) {
      const auto &[perintah, tb] = tertunda_[i];
      double delta = NAN;
      bool ok = false;
      if (perintah == "jeda" && !beku_) {
        beku_ = true;
        t_jeda_ = t;
        // hanya kejadian yang sudah ada saat jeda digeser saat lanjut; kejadian yang ditambahkan sesudahnya
        // memakai waktu mutlaknya
        for (auto &k : kejadian_)
          if (!k.selesai && konveyor(k)) k.geser_lanjut = true;
        ok = true;
      } else if (perintah == "lanjut" && beku_) {
        delta = t - t_jeda_;
        for (auto &k : kejadian_) {
          if (k.selesai || !konveyor(k) || !k.geser_lanjut) continue;
          k.geser_lanjut = false;
          if (!k.aktif) k.t += delta;
          k.t_akhir += delta;
          if (k.jenis == "putar" && k.aktif) k.t0 += delta;
        }
        std::stable_sort(kejadian_.begin(), kejadian_.end(),
                         [](const Kejadian &a, const Kejadian &b) { return a.t < b.t; });
        beku_ = false;
        ok = true;
      }
      if (f_kejadian_.is_open())
        f_kejadian_ << perintah << ",-," << tb << "," << t << "," << it << "," << (ok ? 1 : 0) << "," << delta
                    << ",nan,nan,nan" << std::endl;
    }
    tertunda_.erase(tertunda_.begin(), tertunda_.begin() + static_cast<long>(i));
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
      k.v_perintah = v;
      k.v_ada = true;
    } else if (!k.henti) {
      k.v_ada = false;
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

  // ---------------------------------------------------------------- sel aktif (tampilan saja)
  static gz::math::Color warna(const std::string &teks)
  {
    std::istringstream ss(teks);
    double r = 1, g = 1, b = 1;
    ss >> r >> g >> b;
    return gz::math::Color(r, g, b, 1);
  }

  void baca_sel(const sdf::ElementPtr &e)
  {
    sel_aktif_ = true;
    redup_ = e->Get<double>("redup", 0.35).first;
    menara_ = e->Get<int>("menara_awal", 1).first;
    std::istringstream sm(e->Get<std::string>("menara", "").first);
    for (std::string n; sm >> n;) menara_nama_.push_back(n);
    std::istringstream sw(e->Get<std::string>("warna_menara", "0.1 0.85 0.2 0.95 0.7 0.05 0.9 0.08 0.06").first);
    for (int i = 0; i < 3; ++i) {
      double r, g, b;
      sw >> r >> g >> b;
      warna_menara_[i] = gz::math::Color(r, g, b, 1);
    }
    warna_hijau_ = warna(e->Get<std::string>("warna_hijau", "0.1 0.9 0.2").first);
    warna_merah_ = warna(e->Get<std::string>("warna_merah", "0.95 0.08 0.06").first);
    tol_sensor_ = e->Get<double>("tol_sensor", 0.02).first;
    // mode panel (H8, opsional): visual tombol E-stop yang menyala saat lampu "estop" x = 1; padam = warna asli
    estop_nama_ = e->Get<std::string>("estop", "").first;
    warna_estop_ = warna(e->Get<std::string>("warna_estop", "0.85 0.05 0.04").first);
    for (auto b = e->FindElement("sabuk"); b; b = b->GetNextElement("sabuk")) {
      SabukAktif s;
      s.nama = b->Get<std::string>("nama");
      s.jenis = b->Get<std::string>("jenis");
      s.x0 = b->Get<double>("x0");
      s.x1 = b->Get<double>("x1");
      s.y = b->Get<double>("y");
      s.lebar = b->Get<double>("lebar");
      s.sx = b->Get<double>("sx");
      s.sy = b->Get<double>("sy");
      s.garis = b->Get<std::string>("garis", "").first;
      s.periode = b->Get<double>("periode", 0.0).first;
      s.x_dasar = b->Get<double>("x_dasar", 0.0).first;
      s.lampu_hijau = b->Get<std::string>("lampu_hijau", "").first;
      s.lampu_merah = b->Get<std::string>("lampu_merah", "").first;
      s.led = b->Get<std::string>("led", "").first;
      s.pad = b->Get<std::string>("pad", "").first;
      s.warna_pad = warna(b->Get<std::string>("warna_pad", "1 1 1").first);
      sabuk_.push_back(s);
    }
  }

  Entity visual(const std::string &nama, EntityComponentManager &_ecm)
  {
    auto it = visual_.find(nama);
    if (it != visual_.end()) return it->second;
    Entity v = _ecm.EntityByComponents(gz::sim::components::Name(nama), gz::sim::components::Visual());
    if (v != kNullEntity) visual_[nama] = v;
    return v;
  }

  // material visual: menyala = warna penuh + emisi; padam = warna x redup, tanpa emisi
  void atur_lampu(const std::string &nama, const gz::math::Color &c, bool nyala, EntityComponentManager &_ecm,
                  double f_padam = -1.0)
  {
    Entity v = visual(nama, _ecm);
    if (v == kNullEntity) return;
    std::pair<double, bool> kunci(static_cast<double>(c.R() + 2 * c.G() + 4 * c.B()), nyala);
    auto lama = keadaan_lampu_.find(nama);
    if (lama != keadaan_lampu_.end() && lama->second == kunci) return;
    keadaan_lampu_[nama] = kunci;
    if (f_visual_.is_open())          // mode panel: log setiap perubahan lampu (bukti K-H7)
      f_visual_ << t_sekarang_ << "," << nama << "," << (nyala ? 1 : 0) << "," << c.R() << "," << c.G() << ","
                << c.B() << std::endl;
    const double f = nyala ? 1.0 : (f_padam >= 0.0 ? f_padam : redup_);
    gz::math::Color d(c.R() * f, c.G() * f, c.B() * f, 1);
    gz::math::Color em = nyala ? gz::math::Color(0.9 * c.R(), 0.9 * c.G(), 0.9 * c.B(), 1)
                               : gz::math::Color(0, 0, 0, 1);
    gz::msgs::Visual msg;
    msg.set_name(nama);
    msg.set_id(v);
    gz::msgs::Set(msg.mutable_material()->mutable_ambient(), d);
    gz::msgs::Set(msg.mutable_material()->mutable_diffuse(), d);
    gz::msgs::Set(msg.mutable_material()->mutable_emissive(), em);
    auto *cmd = _ecm.Component<gz::sim::components::VisualCmd>(v);
    if (!cmd) {
      _ecm.CreateComponent(v, gz::sim::components::VisualCmd(msg));
    } else {
      cmd->Data() = msg;
      _ecm.SetChanged(v, gz::sim::components::VisualCmd::typeId,
                      gz::sim::ComponentState::OneTimeChange);
    }
  }

  void perbarui_sel(double t, uint64_t it, EntityComponentManager &_ecm)
  {
    // laju sabuk = perintah gerak objek yang berada di wilayah sabuk itu (langkah ini)
    for (auto &s : sabuk_) s.v = 0.0;
    for (auto &k : kejadian_) {
      if (k.jenis != "gerak" || !k.aktif || k.selesai || !k.v_ada) continue;
      auto it_o = objek_.find(k.objek);
      if (it_o == objek_.end()) continue;
      auto p = gz::sim::worldPose(it_o->second.model, _ecm).Pos();
      // laju nyata objek pada langkah terakhir (gesekan membuat laju efektif sedikit di bawah perintah);
      // perintah dipakai bila belum ada pose sebelumnya atau objek baru dipindah (teleport)
      double v = k.v_perintah.X();
      auto il = x_lalu_.find(k.objek);
      if (il != x_lalu_.end() && t_lalu_ >= 0.0 && t > t_lalu_) {
        const double vu = (p.X() - il->second) / (t - t_lalu_);
        if (vu * v >= 0.0 && std::abs(vu) <= 1.5 * std::abs(v) + 1e-9) v = vu;
      }
      for (auto &s : sabuk_)
        if (p.X() >= s.x0 && p.X() <= s.x1 && std::abs(p.Y() - s.y) <= s.lebar / 2) s.v = v;
    }
    for (auto &[nama, o] : objek_)
      if (o.model != kNullEntity) x_lalu_[nama] = gz::sim::worldPose(o.model, _ecm).Pos().X();
    t_lalu_ = t;
    for (auto &s : sabuk_) {
      // sabuk bergerak: model rusuk dibawa dengan laju sabuk, dikembalikan satu periode (pola periodik)
      if (!s.garis.empty()) {
        if (s.m_garis == kNullEntity)
          s.m_garis = _ecm.EntityByComponents(gz::sim::components::Name(s.garis), gz::sim::components::Model());
        if (s.m_garis != kNullEntity) {
          auto pg = gz::sim::worldPose(s.m_garis, _ecm);
          if (pg.Pos().X() - s.x_dasar >= s.periode)
            gz::sim::Model(s.m_garis).SetWorldPoseCmd(
                _ecm, gz::math::Pose3d(pg.Pos().X() - s.periode, pg.Pos().Y(), pg.Pos().Z(), 0, 0, 0));
          atur_kecepatan(s.m_garis, gz::math::Vector3d(s.v, 0, 0), _ecm);
        }
      }
    }
    if (it % 10 != 0 && inisialisasi_lampu_) return;    // lampu: tiap 10 langkah cukup untuk tampilan
    inisialisasi_lampu_ = true;
    if (!estop_nama_.empty()) atur_lampu(estop_nama_, warna_estop_, estop_nyala_, _ecm, 1.0);
    for (size_t i = 0; i < menara_nama_.size(); ++i) {
      for (int j = 0; j < 3; ++j)
        atur_lampu(menara_nama_[i] + "_" + std::to_string(j), warna_menara_[j], j == menara_, _ecm);
    }
    for (auto &s : sabuk_) {
      bool jalan = std::abs(s.v) > 1e-6;
      if (!s.lampu_hijau.empty()) atur_lampu(s.lampu_hijau, warna_hijau_, jalan, _ecm);
      if (!s.lampu_merah.empty()) atur_lampu(s.lampu_merah, warna_merah_, !jalan, _ecm);
      bool deteksi = false, siap = false, menaruh = false;
      for (auto &[n, o] : objek_) {
        auto p = gz::sim::worldPose(o.link, _ecm).Pos();
        double d = std::hypot(p.X() - s.sx, p.Y() - s.sy);
        if (s.jenis == "masuk" && o.sendi == kNullEntity && d <= tol_sensor_) {
          bool dibawa = false, diputar = false;
          for (auto &k : kejadian_) {
            if (k.objek != n || !k.aktif || k.selesai) continue;
            if (k.jenis == "gerak") dibawa = true;
            if (k.jenis == "putar") diputar = true;
          }
          if (!dibawa) deteksi = true;
          if (!dibawa && !diputar) siap = true;
        }
        if (s.jenis == "keluar" && o.sendi != kNullEntity && d <= tol_sensor_) menaruh = true;
      }
      if (!s.led.empty()) {
        atur_lampu(s.led, deteksi ? warna_hijau_ : warna_merah_, true, _ecm);
      }
      if (!s.pad.empty()) {
        bool terang = s.jenis == "masuk" ? siap : menaruh;
        for (int k = 0; k < 4; ++k) atur_lampu(s.pad + "_" + std::to_string(k), s.warna_pad, terang, _ecm);
      }
    }
  }

  void putar(Kejadian &k, double t, double dt, EntityComponentManager &_ecm)
  {
    auto it_o = objek_.find(k.objek);
    if (it_o == objek_.end() || t + 1e-9 < k.t) return;
    if (!k.aktif) {
      for (auto &g : kejadian_)            // tunggu sabuk selesai membawa objek ini
        if (g.jenis == "gerak" && g.objek == k.objek && g.aktif && !g.selesai) return;
      if (it_o->second.sendi != kNullEntity) {   // terlekat: tidak diputar
        k.selesai = true;
        catat(k, t, 0, false, NAN, NAN, NAN, NAN);
        return;
      }
      k.aktif = true;
      k.yaw0 = gz::sim::worldPose(it_o->second.model, _ecm).Rot().Yaw();
      k.t0 = t;
    }
    Entity m = it_o->second.model;
    auto pose = gz::sim::worldPose(m, _ecm);
    // yaw acuan = rampa dari yaw awal ke target dengan laju vx; perintah = (acuan langkah berikut - yaw)/dt,
    // dibatasi 10 vx (gesekan alas mengurangi kecepatan sudut tiap langkah, umpan balik mengejarnya)
    const double delta = std::remainder(k.yaw - k.yaw0, 2.0 * M_PI);
    const double T = std::abs(delta) / std::max(std::abs(k.vx), 1e-9);
    const double frac = T > 0 ? std::min(1.0, (t + dt - k.t0) / T) : 1.0;
    double galat_acuan = std::remainder(k.yaw0 + delta * frac - pose.Rot().Yaw(), 2.0 * M_PI);
    double galat = std::remainder(k.yaw - pose.Rot().Yaw(), 2.0 * M_PI);
    bool belum = frac < 1.0 || std::abs(galat) > 1e-3;   // 0.06 deg
    if (!k.henti && belum && t < k.t_akhir + 2.0) {
      const double wb = 10.0 * std::abs(k.vx);
      double w = std::clamp(galat_acuan / dt, -wb, wb);
      atur_kecepatan(m, gz::math::Vector3d::Zero, _ecm, w);
    } else if (!k.henti) {
      atur_kecepatan(m, gz::math::Vector3d::Zero, _ecm);
      k.henti = true;
      k.sisa_akhir = std::abs(galat);
      k.t_selesai = t;
    } else {
      _ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(m);
      _ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(m);
      k.selesai = true;
      if (f_kejadian_.is_open())
        f_kejadian_ << "putar," << k.objek << "," << k.t << "," << k.t_selesai << ",0,1," << k.sisa_akhir
                    << ",nan,nan,nan" << std::endl;
    }
  }

  static void atur_kecepatan(Entity m, const gz::math::Vector3d &v, EntityComponentManager &_ecm,
                             double wz = 0.0)
  {
    const gz::math::Vector3d w(0.0, 0.0, wz);
    if (!_ecm.Component<gz::sim::components::LinearVelocityCmd>(m))
      _ecm.CreateComponent(m, gz::sim::components::LinearVelocityCmd(v));
    else
      _ecm.SetComponentData<gz::sim::components::LinearVelocityCmd>(m, v);
    if (!_ecm.Component<gz::sim::components::AngularVelocityCmd>(m))
      _ecm.CreateComponent(m, gz::sim::components::AngularVelocityCmd(w));
    else
      _ecm.SetComponentData<gz::sim::components::AngularVelocityCmd>(m, w);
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
    for (auto &sb : sabuk_) {
      if (sb.garis.empty()) continue;
      f_pose_ << "," << (sb.m_garis != kNullEntity ? gz::sim::worldPose(sb.m_garis, _ecm).Pos().X() : NAN);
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
  std::map<std::string, double> x_lalu_;   // sabuk bergerak: x objek langkah lalu
  double t_lalu_{-1.0};
  std::ofstream f_kejadian_, f_pose_;
  uint64_t baris_{0};
  // sel aktif (tampilan)
  bool sel_aktif_{false}, inisialisasi_lampu_{false};
  double redup_{0.35}, tol_sensor_{0.02};
  int menara_{1};
  std::string estop_nama_;
  gz::math::Color warna_estop_;
  bool estop_nyala_{false};
  std::vector<std::string> menara_nama_;
  gz::math::Color warna_menara_[3], warna_hijau_, warna_merah_;
  std::vector<SabukAktif> sabuk_;
  std::map<std::string, Entity> visual_;
  std::map<std::string, std::pair<double, bool>> keadaan_lampu_;
  // mode panel (hanya aktif lewat perintah jeda/lanjut/batal_pilih dan parameter berkas_visual)
  bool beku_{false};
  double t_jeda_{0.0}, t_sekarang_{0.0};
  std::vector<std::pair<std::string, double>> tertunda_;
  std::ofstream f_visual_;
};
}  // namespace lengan_gripper

GZ_ADD_PLUGIN(lengan_gripper::GripperTerjadwal, gz::sim::System,
              lengan_gripper::GripperTerjadwal::ISystemConfigure,
              lengan_gripper::GripperTerjadwal::ISystemPreUpdate)
