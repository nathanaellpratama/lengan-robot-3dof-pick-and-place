#include "PanelKontrol.hh"

#include <gz/plugin/Register.hh>

namespace lengan_panel
{
PanelKontrol::PanelKontrol() = default;
PanelKontrol::~PanelKontrol() = default;

void PanelKontrol::LoadConfig(const tinyxml2::XMLElement *_elem)
{
  if (this->title.empty()) this->title = "Panel kontrol";
  if (_elem) {
    if (auto *e = _elem->FirstChildElement("topik_perintah"); e && e->GetText()) topik_perintah_ = e->GetText();
    if (auto *e = _elem->FirstChildElement("topik_status"); e && e->GetText()) topik_status_ = e->GetText();
  }
  pub_ = node_.Advertise<gz::msgs::StringMsg>(topik_perintah_);
  node_.Subscribe(topik_status_, &PanelKontrol::TerimaStatus, this);
}

void PanelKontrol::Kirim(const QString &_perintah)
{
  gz::msgs::StringMsg m;
  m.set_data(_perintah.toStdString());
  pub_.Publish(m);
}

QString PanelKontrol::Status() const
{
  std::lock_guard<std::mutex> kunci(mutex_);
  return status_;
}

void PanelKontrol::TerimaStatus(const gz::msgs::StringMsg &_msg)
{
  // dipanggil dari utas gz-transport: simpan lalu beri tahu QML lewat antrean event Qt
  {
    std::lock_guard<std::mutex> kunci(mutex_);
    status_ = QString::fromStdString(_msg.data());
  }
  QMetaObject::invokeMethod(this, [this]() { emit StatusBerubah(); }, Qt::QueuedConnection);
}
}  // namespace lengan_panel

GZ_ADD_PLUGIN(lengan_panel::PanelKontrol, gz::gui::Plugin)
