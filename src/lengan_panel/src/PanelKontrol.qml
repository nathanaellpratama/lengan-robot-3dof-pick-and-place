// Panel kontrol sel kerja: dua grup (LENGAN, KONVEYOR) dengan Start / Stop / E-STOP, satu RESET, status runner.
// Tombol hanya memanggil PanelKontrol.Kirim(perintah); keputusan sah/tidaknya ada di runner (panel_jalan.py).
import QtQuick 2.9
import QtQuick.Controls 2.2
import QtQuick.Layouts 1.3

Rectangle {
  id: akar
  Layout.minimumWidth: 290
  Layout.minimumHeight: 560
  anchors.fill: parent
  color: "#2b2f33"

  // status JSON dari runner; diperbarui otomatis lewat sinyal NOTIFY properti status
  property var st: {
    var teks = PanelKontrol.status
    try { return JSON.parse(teks) } catch (e) { return ({}) }
  }

  function warnaKeadaan(k) {
    if (k === "JALAN") return "#2e9e44"
    if (k === "ESTOP") return "#d32f2f"
    if (k === undefined) return "#777777"
    return "#e0a800"
  }

  component Tombol: Button {
    id: tb
    property color warna: "#555"
    property string perintah: ""
    Layout.fillWidth: true
    implicitHeight: 40
    font.pixelSize: 15
    font.bold: true
    contentItem: Text { text: tb.text; font: tb.font; color: "white"
                        horizontalAlignment: Text.AlignHCenter; verticalAlignment: Text.AlignVCenter }
    background: Rectangle { radius: 6; color: tb.down ? Qt.darker(tb.warna, 1.4) : tb.warna
                            border.color: Qt.darker(tb.warna, 1.6); border.width: 2 }
    onClicked: PanelKontrol.Kirim(perintah)
  }

  component Grup: Rectangle {
    id: g
    property string judul: ""
    property string awalan: ""
    property string keadaan: ""
    Layout.fillWidth: true
    implicitHeight: kol.implicitHeight + 20
    radius: 8
    color: "#383d42"
    border.color: "#555b61"
    ColumnLayout {
      id: kol
      anchors.fill: parent
      anchors.margins: 10
      spacing: 8
      RowLayout {
        Label { text: g.judul; color: "white"; font.pixelSize: 17; font.bold: true; Layout.fillWidth: true }
        Rectangle { width: 14; height: 14; radius: 7; color: akar.warnaKeadaan(g.keadaan) }
        Label { text: g.keadaan || "-"; color: "white"; font.pixelSize: 14 }
      }
      RowLayout {
        spacing: 8
        Tombol { text: "START"; warna: "#2e9e44"; perintah: g.awalan + "_start" }
        Tombol { text: "STOP"; warna: "#ef7d00"; perintah: g.awalan + "_stop" }
      }
      Tombol { text: "E-STOP"; warna: "#c62828"; perintah: g.awalan + "_estop"; implicitHeight: 62
               font.pixelSize: 22 }
    }
  }

  ColumnLayout {
    anchors.fill: parent
    anchors.margins: 10
    spacing: 10
    Grup { judul: "LENGAN"; awalan: "lengan"; keadaan: akar.st.lengan || "" }
    Grup { judul: "KONVEYOR"; awalan: "konv"; keadaan: akar.st.konveyor || "" }
    Tombol { text: "RESET"; warna: "#1e6fd9"; perintah: "reset"; implicitHeight: 46 }
    Rectangle {
      Layout.fillWidth: true
      Layout.fillHeight: true
      radius: 6
      color: "#1f2326"
      Label {
        anchors.fill: parent
        anchors.margins: 8
        color: "#d8dde2"
        font.family: "monospace"
        font.pixelSize: 12
        wrapMode: Text.Wrap
        text: akar.st.t === undefined ? "menunggu status runner\n(/panel/status)" :
              "t = " + akar.st.t.toFixed(1) + " s\n" +
              "lengan   : " + akar.st.lengan + "\n" +
              "konveyor : " + akar.st.konveyor + "\n" +
              "menara   : " + akar.st.menara + "\n" +
              "transfer : " + akar.st.transfer_selesai + " selesai\n" +
              (akar.st.menunggu ? "menunggu : " + akar.st.menunggu + "\n" : "") +
              (akar.st.pesan ? "terakhir : " + akar.st.pesan : "")
      }
    }
  }
}
