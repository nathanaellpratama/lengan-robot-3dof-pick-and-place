// Plugin gz-gui panel kontrol sel kerja (mode panel HMI, docs/hmi_rancangan.md bagian 6).
// Tombol hanya menerbitkan gz.msgs.StringMsg ke /panel/perintah; teks status dari /panel/status (JSON runner).
#ifndef LENGAN_PANEL_PANEL_KONTROL_HH_
#define LENGAN_PANEL_PANEL_KONTROL_HH_

#include <mutex>
#include <string>

#include <gz/gui/Plugin.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>

namespace lengan_panel
{
class PanelKontrol : public gz::gui::Plugin
{
  Q_OBJECT
  Q_PROPERTY(QString status READ Status NOTIFY StatusBerubah)

public:
  PanelKontrol();
  ~PanelKontrol() override;
  void LoadConfig(const tinyxml2::XMLElement *_elem) override;

  // dipanggil tombol QML: "lengan_start", "lengan_stop", "lengan_estop", "konv_start", "konv_stop",
  // "konv_estop", "reset"
  Q_INVOKABLE void Kirim(const QString &_perintah);
  QString Status() const;

signals:
  void StatusBerubah();

private:
  void TerimaStatus(const gz::msgs::StringMsg &_msg);

  gz::transport::Node node_;
  gz::transport::Node::Publisher pub_;
  std::string topik_perintah_{"/panel/perintah"};
  std::string topik_status_{"/panel/status"};
  QString status_;
  mutable std::mutex mutex_;
};
}  // namespace lengan_panel

#endif
