//========================================================================
//  This software is free: you can redistribute it and/or modify
//  it under the terms of the GNU Lesser General Public License Version 3,
//  as published by the Free Software Foundation.
//
//  This software is distributed in the hope that it will be useful,
//  but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//  GNU Lesser General Public License for more details.
//
//  You should have received a copy of the GNU Lesser General Public License
//  Version 3 in the file COPYING that came with this distribution.
//  If not, see <http://www.gnu.org/licenses/>.
//========================================================================
/*!
\file    gui_mainwindow.cc
\brief   GUI for F1/10 car.
\author  Joydeep Biswas, (C) 2019
*/
//========================================================================

#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/select.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <sys/statvfs.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/un.h>
#include <sys/utsname.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <string.h>
#include <unistd.h>

#include "gui_mainwindow.h"

#include <string>
#include <vector>
#include <algorithm>
#include <chrono>
#include <cmath>

#include <QApplication>
#include <QDesktopWidget>
#include <QAbstractButton>
#include <QMessageBox>
#include <QPushButton>
#include <QBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QString>
#include <QTime>
#include <QTimer>
#include <QWidget>
#include <QGroupBox>
#include <QTabWidget>
#include <QPixmap>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QSizePolicy>
#include <QProcess>
#include <QDir>
#include <QFileInfo>
#include <QTextStream>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScrollBar>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include <opencv2/opencv.hpp>

#include "std_msgs/msg/string.hpp"

#include "vector_display.h"

using std::string;
using std::vector;
using vector_display::VectorDisplay;

namespace {

ut_automata_gui::StatusLed* imu_led_ = nullptr;
ut_automata_gui::StatusLed* drive_led_ = nullptr;
ut_automata_gui::StatusLed* joystick_led_ = nullptr;
ut_automata_gui::StatusLed* lidar_led_ = nullptr;
ut_automata_gui::RealStatus* throttle_status_ = nullptr;
ut_automata_gui::RealStatus* steering_status_ = nullptr;

string GetWorkspaceDir() {
  const QByteArray env_ws = qgetenv("ROBORACER_WS");
  if (!env_ws.isEmpty()) {
    return env_ws.toStdString();
  }
  return QDir::homePath().toStdString() + "/roboracer_ws";
}

string GetPlanControlSocketPath() {
  const QByteArray env_sock = qgetenv("ROBORACER_PLAN_SOCKET");
  if (!env_sock.isEmpty()) {
    return env_sock.toStdString();
  }
  return "/run/user/" + std::to_string(static_cast<unsigned long>(getuid())) +
         "/roboracer-plan-control/control.sock";
}

bool IsArm64Host() {
  struct utsname info;
  if (uname(&info) != 0) {
    return false;
  }
  const string machine(info.machine);
  return machine == "aarch64" || machine == "arm64";
}

vector<string> DiscoverLocalAirfieldPlans() {
  vector<string> plans;
  const QDir plans_dir(QString::fromStdString(GetWorkspaceDir() + "/plans"));
  if (!plans_dir.exists()) {
    return plans;
  }
  const QFileInfoList entries =
      plans_dir.entryInfoList(QStringList() << "*.yaml", QDir::Files, QDir::Name);
  static const QRegularExpression kWindowsRe("(^|\\n)windows:");
  static const QRegularExpression kSimulatorRe("(^|\\n)\\s*-?\\s*package:\\s*simulator\\b");
  const bool arm64 = IsArm64Host();
  for (const QFileInfo& entry : entries) {
    QFile file(entry.absoluteFilePath());
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
      continue;
    }
    const QString text = QString::fromUtf8(file.readAll());
    if (!kWindowsRe.match(text).hasMatch()) {
      continue;
    }
    if (arm64 && kSimulatorRe.match(text).hasMatch()) {
      continue;
    }
    plans.push_back(entry.completeBaseName().toStdString());
  }
  std::sort(plans.begin(), plans.end());
  return plans;
}

bool SendPlanControlRequest(const QJsonObject& req, QJsonObject* resp) {
  const string sock_path = GetPlanControlSocketPath();
  if (sock_path.size() >= sizeof(sockaddr_un::sun_path)) {
    return false;
  }

  const int fd = socket(AF_UNIX, SOCK_STREAM, 0);
  if (fd < 0) {
    return false;
  }

  struct timeval tv;
  tv.tv_sec = 0;
  tv.tv_usec = 500000;
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

  struct sockaddr_un addr;
  memset(&addr, 0, sizeof(addr));
  addr.sun_family = AF_UNIX;
  snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", sock_path.c_str());

  if (connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
    close(fd);
    return false;
  }

  QByteArray payload = QJsonDocument(req).toJson(QJsonDocument::Compact);
  payload.append('\n');
  ssize_t total_sent = 0;
  while (total_sent < payload.size()) {
    const ssize_t n =
        send(fd, payload.constData() + total_sent, payload.size() - total_sent, 0);
    if (n <= 0) {
      close(fd);
      return false;
    }
    total_sent += n;
  }

  QByteArray response_buf;
  char buf[4096];
  while (true) {
    const ssize_t n = recv(fd, buf, sizeof(buf), 0);
    if (n <= 0) {
      break;
    }
    response_buf.append(buf, static_cast<int>(n));
    if (response_buf.contains('\n')) {
      break;
    }
  }
  close(fd);

  const int nl = response_buf.indexOf('\n');
  if (nl >= 0) {
    response_buf.truncate(nl);
  }
  if (response_buf.isEmpty()) {
    return false;
  }

  QJsonParseError err;
  const QJsonDocument doc = QJsonDocument::fromJson(response_buf, &err);
  if (err.error != QJsonParseError::NoError || !doc.isObject()) {
    return false;
  }
  *resp = doc.object();
  return true;
}

double MonotonicSeconds() {
  using Clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

float Estimate3SLipoSocPct(float voltage) {
  static constexpr struct {
    float v;
    float soc;
  } kCurve[] = {
      {12.60f, 100.0f},
      {12.45f, 95.0f},
      {12.33f, 90.0f},
      {12.06f, 80.0f},
      {11.85f, 70.0f},
      {11.61f, 60.0f},
      {11.52f, 50.0f},
      {11.40f, 40.0f},
      {11.31f, 30.0f},
      {11.19f, 20.0f},
      {11.07f, 10.0f},
      {10.83f, 5.0f},
      {10.20f, 0.0f},
  };
  constexpr int n = static_cast<int>(sizeof(kCurve) / sizeof(kCurve[0]));
  if (voltage >= kCurve[0].v) return 100.0f;
  if (voltage <= kCurve[n - 1].v) return 0.0f;
  for (int i = 0; i < n - 1; ++i) {
    if (voltage >= kCurve[i + 1].v) {
      const float span = kCurve[i].v - kCurve[i + 1].v;
      const float t = (span > 0.0f) ? (voltage - kCurve[i + 1].v) / span : 0.0f;
      return kCurve[i + 1].soc + t * (kCurve[i].soc - kCurve[i + 1].soc);
    }
  }
  return 0.0f;
}

QString FormatRemainingTime(float minutes) {
  if (minutes < 1.0f) {
    return "<1m";
  }
  const int total_min = static_cast<int>(std::lround(minutes));
  if (total_min < 60) {
    return QString("~%1m").arg(total_min);
  }
  const int hours = total_min / 60;
  const int mins = total_min % 60;
  return QString("~%1h%2m").arg(hours).arg(mins, 2, 10, QChar('0'));
}

string GetCallerDisplay() {
  const string display = qgetenv("DISPLAY").trimmed().toStdString();
  if (display.rfind(":0", 0) == 0) {
    return ":0";
  }
  return display;
}

string GetWifiAndWgIPs() {
  string wifi_ip;
  string wg_ip;
  struct ifaddrs* if_addrs = nullptr;
  if (getifaddrs(&if_addrs) != 0 || if_addrs == nullptr) {
    return "WiFi: --\nwg0: --";
  }

  for (struct ifaddrs* ifa = if_addrs; ifa != nullptr; ifa = ifa->ifa_next) {
    if (!ifa->ifa_addr || ifa->ifa_addr->sa_family != AF_INET || !ifa->ifa_name) {
      continue;
    }
    const string name(ifa->ifa_name);
    char buf[INET_ADDRSTRLEN];
    void* addr_ptr = &reinterpret_cast<struct sockaddr_in*>(ifa->ifa_addr)->sin_addr;
    if (!inet_ntop(AF_INET, addr_ptr, buf, sizeof(buf))) {
      continue;
    }
    if (name.rfind("wl", 0) == 0 && wifi_ip.empty()) {
      wifi_ip = string(buf);
    } else if (name == "wg0" && wg_ip.empty()) {
      wg_ip = string(buf);
    }
  }
  freeifaddrs(if_addrs);

  return "WiFi: " + (wifi_ip.empty() ? "--" : wifi_ip) + "\n" +
         "wg0: " + (wg_ip.empty() ? "--" : wg_ip);
}

bool ProbeLocalPort(int port) {
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) {
    return false;
  }
  const int flags = fcntl(fd, F_GETFL, 0);
  if (flags >= 0) {
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
  }
  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

  int rc = connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr));
  if (rc == 0) {
    close(fd);
    return true;
  }
  if (errno != EINPROGRESS) {
    close(fd);
    return false;
  }
  fd_set wfds;
  FD_ZERO(&wfds);
  FD_SET(fd, &wfds);
  struct timeval tv{0, 150000};
  rc = select(fd + 1, nullptr, &wfds, nullptr, &tv);
  bool ok = false;
  if (rc > 0) {
    int so_err = 0;
    socklen_t len = sizeof(so_err);
    if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &len) == 0 && so_err == 0) {
      ok = true;
    }
  }
  close(fd);
  return ok;
}

}  // namespace

namespace ut_automata_gui {

CameraDisplay::CameraDisplay(QWidget* parent) : QLabel(parent) {
  setScaledContents(false);  // We'll handle scaling manually for better control
  setAlignment(Qt::AlignCenter);
  setStyleSheet("border: 2px solid black; background-color: #f0f0f0;");
  setText("Waiting for Camera Feed...");
  setWordWrap(true);
  
  QFont font("Arial");
  font.setPointSize(16);
  setFont(font);
  
  // Allow the widget to expand
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void CameraDisplay::UpdateImage(const QPixmap& pixmap) {
  current_image_ = pixmap;
  
  // Get the current widget size for scaling
  QSize widget_size = size();

  // Scale the image to fit the widget while maintaining aspect ratio
  QPixmap scaled_pixmap = pixmap.scaled(widget_size, Qt::KeepAspectRatio, Qt::SmoothTransformation);
  
  setPixmap(scaled_pixmap);
}

void CameraDisplay::resizeEvent(QResizeEvent* event) {
  QLabel::resizeEvent(event);
  
  // If we have a current image, rescale it to the new size
  if (!current_image_.isNull()) {
    QPixmap scaled_pixmap = current_image_.scaled(size(), Qt::KeepAspectRatio, Qt::SmoothTransformation);
    setPixmap(scaled_pixmap);
  }
}

StatusLed::StatusLed(QString name, bool is_recording_led) : led_(nullptr) {
  QFont font("Arial");
  font.setPointSize(15);
  QLabel* label = new QLabel(name);
  label->setFont(font);
  led_ = new Led(is_recording_led);
  led_->setFixedSize(30, 30);
  QHBoxLayout* layout = new QHBoxLayout();
  layout->addWidget(label);
  layout->addWidget(led_);
  setLayout(layout);
}

void StatusLed::SetStatus(bool value) {
  led_->SetStatus(value);
}

void StatusLed::SetRecordingState(Led::RecordingState state) {
  led_->SetRecordingState(state);
}

DiskSpaceBar::DiskSpaceBar(QWidget* parent) 
    : QWidget(parent), used_gb_(0.0f), total_gb_(0.0f) {
  setFixedHeight(24); // 12pt font tall, with some padding
  
  QHBoxLayout* layout = new QHBoxLayout(this);
  layout->setContentsMargins(5, 2, 5, 2);
  
  used_label_ = new QLabel("0 GB");
  available_label_ = new QLabel("0 GB");
  
  QFont font("Arial", 8); // Small font for compact display
  used_label_->setFont(font);
  available_label_->setFont(font);
  
  layout->addWidget(used_label_);
  layout->addStretch();
  layout->addWidget(available_label_);
  
  setLayout(layout);
  
  // Get initial disk space
  struct statvfs stat;
  if (statvfs("/home", &stat) == 0) {
    total_gb_ = (stat.f_blocks * stat.f_frsize) / (1024.0 * 1024.0 * 1024.0);
    used_gb_ = ((stat.f_blocks - stat.f_bavail) * stat.f_frsize) / (1024.0 * 1024.0 * 1024.0);
    float available_gb = (stat.f_bavail * stat.f_frsize) / (1024.0 * 1024.0 * 1024.0);
    
    used_label_->setText(QString::number(used_gb_, 'f', 1) + " GB");
    available_label_->setText(QString::number(available_gb, 'f', 1) + " GB");
  }
}

void DiskSpaceBar::UpdateDiskSpace(float used_gb, float total_gb) {
  used_gb_ = used_gb;
  total_gb_ = total_gb;
  float available_gb = total_gb_ - used_gb_;
  
  used_label_->setText(QString::number(used_gb_, 'f', 1) + " GB");
  available_label_->setText(QString::number(available_gb, 'f', 1) + " GB");
  
  update(); // Trigger repaint
}

void DiskSpaceBar::paintEvent(QPaintEvent* event) {
  QPainter painter(this);
  
  // Draw background
  painter.fillRect(rect(), QColor(240, 240, 240));
  
  // Draw border
  painter.setPen(QPen(Qt::black, 1));
  painter.drawRect(rect().adjusted(0, 0, -1, -1));
  
  if (total_gb_ > 0) {
    float usage_ratio = used_gb_ / total_gb_;
    int bar_width = width() - 2; // Account for border
    int used_width = static_cast<int>(bar_width * usage_ratio);
    
    // Choose color based on usage
    QColor bar_color;
    if (usage_ratio < 0.8) {
      bar_color = QColor(0, 200, 0); // Green
    } else if (usage_ratio < 0.9) {
      bar_color = QColor(255, 165, 0); // Orange
    } else {
      bar_color = QColor(255, 0, 0); // Red
    }
    
    // Draw usage bar
    painter.fillRect(1, 1, used_width, height() - 2, bar_color);
  }
}

BatteryBar::BatteryBar(int num_slots, QWidget* parent)
    : QWidget(parent), num_slots_(num_slots), soc_pct_(0.0f), valid_(false) {
  setFixedSize(104, 22);
}

void BatteryBar::SetCharge(float soc_pct, bool valid) {
  const float clamped = std::max(0.0f, std::min(100.0f, soc_pct));
  if (valid_ == valid && std::fabs(soc_pct_ - clamped) < 0.25f) {
    return;
  }
  valid_ = valid;
  soc_pct_ = clamped;
  update();
}

void BatteryBar::paintEvent(QPaintEvent* /*event*/) {
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, false);

  const int nub_w = 5;
  const int body_w = width() - nub_w - 1;
  const int body_h = height() - 2;
  const QRect body_rect(0, 1, body_w, body_h);

  painter.fillRect(body_rect, QColor(245, 245, 245));
  painter.setPen(QPen(QColor(60, 60, 60), 1));
  painter.drawRect(body_rect);

  const int nub_h = std::max(6, body_h / 2);
  const int nub_y = 1 + (body_h - nub_h) / 2;
  painter.fillRect(QRect(body_w + 1, nub_y, nub_w - 1, nub_h), QColor(60, 60, 60));

  int filled_slots = 0;
  if (valid_) {
    const float slot_step = 100.0f / static_cast<float>(num_slots_);
    filled_slots = static_cast<int>(std::lround(soc_pct_ / slot_step));
    if (soc_pct_ > 0.0f && filled_slots < 1) {
      filled_slots = 1;
    }
    filled_slots = std::max(0, std::min(num_slots_, filled_slots));
  }

  QColor fill_color(170, 170, 170);
  if (valid_) {
    if (soc_pct_ >= 50.0f) {
      fill_color = QColor(0, 195, 0);
    } else if (soc_pct_ >= 25.0f) {
      fill_color = QColor(255, 165, 0);
    } else {
      fill_color = QColor(235, 40, 40);
    }
  }

  const int pad = 3;
  const int gap = 2;
  const int inner_w = body_w - 2 * pad + 1;
  const int inner_h = body_h - 2 * pad + 1;
  const int slot_w = std::max(3, (inner_w - (num_slots_ - 1) * gap) / num_slots_);
  const int total_slots_w = num_slots_ * slot_w + (num_slots_ - 1) * gap;
  const int start_x = pad + std::max(0, (inner_w - total_slots_w) / 2);

  for (int i = 0; i < num_slots_; ++i) {
    const int x = start_x + i * (slot_w + gap);
    const QRect slot_rect(x, 1 + pad, slot_w, inner_h);
    if (valid_ && i < filled_slots) {
      painter.fillRect(slot_rect, fill_color);
    } else {
      painter.fillRect(slot_rect, QColor(215, 215, 215));
    }
  }
}

RealStatus::RealStatus(bool horizontal) : horizontal_(horizontal), value_(0) {
  if (horizontal) {
    setFixedHeight(48);
  } else {
    setFixedWidth(48);
  }
  setFrameStyle(QFrame::Box | QFrame::Plain);
  setLineWidth(2);
  setMidLineWidth(1);
}


void RealStatus::paintEvent(QPaintEvent *event) {
  static const QBrush kWhiteBrush = QBrush(QColor(255, 255, 255));
  static const QBrush kGreenBrush = QBrush(QColor(0, 225, 0));
  static const QBrush kRedBrush = QBrush(QColor(255, 0, 0));
  QPainter painter;
  painter.begin(this);
  painter.fillRect(QRectF(0, 0, width(), height()), kWhiteBrush);
  static QPen black_pen_(Qt::black);
  black_pen_.setWidth(4);
  painter.setPen(black_pen_);
  if (horizontal_) {
    if (value_ > 0.0) {
      painter.fillRect(QRectF(
          width() / 2.0,
          0,
          value_ * 0.5 * width(),
          height()), 
          kGreenBrush);
    } else {
      painter.fillRect(QRectF(
          width() / 2.0 + value_ * 0.5 * width(),
          0,
          -value_ * 0.5 * width(),
          height()),
          kRedBrush);
    }
    painter.drawLine(width() / 2, 0, width() / 2, height());
  } else {
    if (value_ > 0.0) {
      painter.fillRect(QRectF(
          0, 
          height() / 2 - value_ * 0.5 * height(),
          width(), 
          value_ * 0.5 * height()),
          kGreenBrush);
    } else {
      painter.fillRect(QRectF(
          0,
          height() / 2, 
          width(),
          -value_ * 0.5 * height()), 
          kRedBrush);
    }
    painter.drawLine(0, height() / 2, width(), height() / 2);
  }
  painter.drawLine(0, 0, 0, height());
  painter.drawLine(width(), height(), 0, height());
  painter.drawLine(width(), height(), width(), 0);
  painter.drawLine(0, 0, width(), 0);
  painter.end();
}

MainWindow::MainWindow(QWidget* parent) :
    ipaddr_label_(nullptr),
    tab_widget_(nullptr),
    camera_display_(nullptr),
    main_layout_(nullptr),
    display_(nullptr),
    status_label_(nullptr),
    battery_bar_(nullptr),
    battery_label_(nullptr),
    smoothed_voltage_(0.0f),
    has_battery_sample_(false),
    battery_start_time_s_(0.0),
    battery_start_soc_(0.0f),
    disk_space_bar_(nullptr),
    stop_config_button_(nullptr),
    config_buttons_layout_(nullptr),
    config_status_label_(nullptr),
    config_busy_(false),
    vnc_led_(nullptr),
    vnc_label_(nullptr),
    start_vnc_button_(nullptr),
    recording_led_(nullptr),
    recorder_widget_(nullptr) {
  this->setWindowTitle("UT AUTOmataGUI");
  
  // Ensure window takes full screen space
  setMinimumSize(800, 480);  // Set a reasonable minimum size
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  
  camera_display_ = new CameraDisplay();
  
  QPushButton* close_button = new QPushButton("Close");
  close_button->setFocusPolicy(Qt::NoFocus);
  close_button->setFixedHeight(52);
  close_button->setFont(QFont("Arial", 12));
  QHBoxLayout* top_bar = new QHBoxLayout();
  QFont font("Arial");
  font.setPointSize(20);

  QFont top_small_font("Arial", 11);
  ipaddr_label_ = new QLabel();
  ipaddr_label_->setFont(top_small_font);
  ipaddr_label_->setWordWrap(false);

  QWidget* vnc_widget = new QWidget();
  QHBoxLayout* vnc_layout = new QHBoxLayout(vnc_widget);
  vnc_layout->setContentsMargins(4, 0, 4, 0);
  vnc_layout->setSpacing(5);
  vnc_led_ = new Led(false);
  vnc_led_->setFixedSize(20, 20);
  vnc_label_ = new QLabel("VNC\nOff");
  vnc_label_->setFont(top_small_font);
  vnc_layout->addWidget(vnc_led_);
  vnc_layout->addWidget(vnc_label_);

  start_vnc_button_ = new QPushButton("Start VNC");
  QFont vnc_btn_font("Arial", 12, QFont::Bold);
  start_vnc_button_->setFont(vnc_btn_font);
  start_vnc_button_->setFixedHeight(52);
  start_vnc_button_->setFocusPolicy(Qt::NoFocus);
  connect(start_vnc_button_, SIGNAL(clicked()), this, SLOT(StartVncServer()));

  QWidget* status_battery_widget = new QWidget();
  QVBoxLayout* status_battery_layout = new QVBoxLayout(status_battery_widget);
  status_battery_layout->setContentsMargins(0, 0, 0, 0);
  status_battery_layout->setSpacing(2);

  status_label_ = new QLabel("Drive: No VESC");
  status_label_->setFont(QFont("Arial", 13, QFont::Bold));
  status_label_->setStyleSheet("color: #666666;");
  status_label_->setAlignment(Qt::AlignHCenter);

  QHBoxLayout* battery_row_layout = new QHBoxLayout();
  battery_row_layout->setContentsMargins(0, 0, 0, 0);
  battery_row_layout->setSpacing(6);
  battery_bar_ = new BatteryBar(8);
  battery_label_ = new QLabel("--V / --");
  battery_label_->setFont(top_small_font);
  battery_row_layout->addWidget(battery_bar_);
  battery_row_layout->addWidget(battery_label_);

  status_battery_layout->addWidget(status_label_);
  status_battery_layout->addLayout(battery_row_layout);
  
  // Add recording indicator
  recording_led_ = new StatusLed("REC", true);  // true = use grey when off
  recording_led_->setFixedHeight(52);
  recording_led_->setVisible(false);  // Initially hidden until recorder node is detected
  
  top_bar->addWidget(ipaddr_label_);
  top_bar->addWidget(vnc_widget);
  top_bar->addWidget(start_vnc_button_);
  top_bar->addStretch();
  top_bar->addWidget(recording_led_);
  top_bar->addStretch();
  top_bar->addWidget(status_battery_widget);
  top_bar->addStretch();
  top_bar->addWidget(close_button);

  tab_widget_ = new QTabWidget();
  font.setPointSize(20);
  tab_widget_->setFont(font);
  {
    QWidget* ros_group = new QWidget();
    QSizePolicy expanding_policy;
    expanding_policy.setVerticalPolicy(QSizePolicy::Expanding);
    expanding_policy.setHorizontalPolicy(QSizePolicy::Expanding);
    
    // Create main horizontal layout
    QHBoxLayout* main_config_layout = new QHBoxLayout();
    
    // Left side - Airfield plans in a scrollable column for 800x480 touchscreen
    QWidget* left_widget = new QWidget();
    QVBoxLayout* left_layout = new QVBoxLayout();
    QLabel* config_label = new QLabel("Available Airfield Plans:");
    config_label->setFont(font);
    left_layout->addWidget(config_label);
    
    QScrollArea* plans_scroll = new QScrollArea();
    plans_scroll->setWidgetResizable(true);
    plans_scroll->setFrameShape(QFrame::NoFrame);
    plans_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    plans_scroll->verticalScrollBar()->setStyleSheet(
        "QScrollBar:vertical { width: 40px; background: #e0e0e0; margin: 0px; }"
        "QScrollBar::handle:vertical { background: #606060; min-height: 48px; border-radius: 6px; }"
        "QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0px; }");
    QWidget* buttons_container = new QWidget();
    config_buttons_layout_ = new QVBoxLayout(buttons_container);
    config_buttons_layout_->setContentsMargins(0, 0, 8, 0);
    config_buttons_layout_->setSpacing(8);
    config_buttons_layout_->addStretch();
    plans_scroll->setWidget(buttons_container);

    QFont scroll_btn_font("Arial", 22, QFont::Bold);
    QPushButton* scroll_up_btn = new QPushButton(QString::fromUtf8("\u25b2"));
    scroll_up_btn->setFont(scroll_btn_font);
    scroll_up_btn->setFixedWidth(56);
    scroll_up_btn->setMinimumHeight(64);
    scroll_up_btn->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Expanding);
    scroll_up_btn->setFocusPolicy(Qt::NoFocus);
    scroll_up_btn->setAutoRepeat(true);
    scroll_up_btn->setAutoRepeatDelay(250);
    scroll_up_btn->setAutoRepeatInterval(80);

    QPushButton* scroll_down_btn = new QPushButton(QString::fromUtf8("\u25bc"));
    scroll_down_btn->setFont(scroll_btn_font);
    scroll_down_btn->setFixedWidth(56);
    scroll_down_btn->setMinimumHeight(64);
    scroll_down_btn->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Expanding);
    scroll_down_btn->setFocusPolicy(Qt::NoFocus);
    scroll_down_btn->setAutoRepeat(true);
    scroll_down_btn->setAutoRepeatDelay(250);
    scroll_down_btn->setAutoRepeatInterval(80);

    connect(scroll_up_btn, &QPushButton::clicked, [plans_scroll]() {
      QScrollBar* bar = plans_scroll->verticalScrollBar();
      bar->setValue(bar->value() - 120);
    });
    connect(scroll_down_btn, &QPushButton::clicked, [plans_scroll]() {
      QScrollBar* bar = plans_scroll->verticalScrollBar();
      bar->setValue(bar->value() + 120);
    });

    QVBoxLayout* scroll_btns_layout = new QVBoxLayout();
    scroll_btns_layout->setSpacing(8);
    scroll_btns_layout->addWidget(scroll_up_btn);
    scroll_btns_layout->addWidget(scroll_down_btn);

    QHBoxLayout* plans_area_layout = new QHBoxLayout();
    plans_area_layout->setSpacing(8);
    plans_area_layout->addWidget(plans_scroll, 1);
    plans_area_layout->addLayout(scroll_btns_layout, 0);
    left_layout->addLayout(plans_area_layout, 1);
    left_widget->setLayout(left_layout);
    
    // Right side - Control buttons and status
    QWidget* right_widget = new QWidget();
    QVBoxLayout* right_layout = new QVBoxLayout();
    
    stop_config_button_ = new QPushButton("Stop Configuration");
    stop_config_button_->setFont(font);
    stop_config_button_->setFocusPolicy(Qt::NoFocus);
    stop_config_button_->setSizePolicy(expanding_policy);
    stop_config_button_->setEnabled(false);  // Initially disabled
    connect(stop_config_button_, SIGNAL(clicked()), this, SLOT(StopAirfieldConfiguration()));
    
    QFont status_font("Arial", 14);
    config_status_label_ = new QLabel("");
    config_status_label_->setFont(status_font);
    config_status_label_->setWordWrap(true);
    config_status_label_->setAlignment(Qt::AlignTop | Qt::AlignLeft);

    right_layout->addWidget(stop_config_button_);
    right_layout->addWidget(config_status_label_);
    right_layout->addStretch();  // Fill remaining space
    right_widget->setLayout(right_layout);
    
    // Add left and right widgets to main layout
    main_config_layout->addWidget(left_widget, 2);  // Give more space to left side
    main_config_layout->addWidget(right_widget, 1);
    
    ros_group->setLayout(main_config_layout);
    
    // Grid layout
    QWidget* main_widget = new QWidget();
    imu_led_ = new StatusLed("IMU");
    drive_led_ = new StatusLed("Drive");
    lidar_led_ = new StatusLed("LIDAR");
    joystick_led_ = new StatusLed("Joystick");
    throttle_status_ = new RealStatus(false);
    steering_status_ = new RealStatus(true);

    QGridLayout* main_layout = new QGridLayout();
    main_layout->setContentsMargins(5, 5, 5, 5);  // Minimal margins
    main_layout->setSpacing(5);  // Minimal spacing
    main_layout->addWidget(camera_display_, 0, 0, 4, 4);
    main_layout->addWidget(imu_led_, 0, 5, 1, 1);
    main_layout->addWidget(drive_led_, 0, 6, 1, 1);
    main_layout->addWidget(lidar_led_, 1, 5, 1, 1);
    main_layout->addWidget(joystick_led_, 1, 6, 1, 1);
    main_layout->addWidget(throttle_status_, 0, 7, 3, 1);
    main_layout->addWidget(steering_status_, 3, 5, 1, 3);
    
    // Set column stretch factors to ensure proper expansion
    main_layout->setColumnStretch(0, 4);  // Camera takes most space
    main_layout->setColumnStretch(1, 4);
    main_layout->setColumnStretch(2, 4);
    main_layout->setColumnStretch(3, 4);
    main_layout->setColumnStretch(4, 0);  // Control columns get minimal space
    main_layout->setColumnStretch(5, 1);
    main_layout->setColumnStretch(6, 1);
    main_layout->setColumnStretch(7, 1);
    
    main_widget->setLayout(main_layout);

    tab_widget_->addTab(main_widget, "Main");
    tab_widget_->addTab(ros_group, tr("Configurations"));
    
    // Create Recorder Tab
    recorder_widget_ = new QWidget();
    QVBoxLayout* recorder_layout = new QVBoxLayout();
    
    QLabel* recorder_title = new QLabel("Recording Topics");
    recorder_title->setFont(font);
    recorder_layout->addWidget(recorder_title);
    
    // Create scroll area for topics
    QWidget* topics_container = new QWidget();
    QVBoxLayout* topics_layout = new QVBoxLayout();
    topics_container->setLayout(topics_layout);
    
    // Initialize default topics
    selected_topics_ = {
      "/scan",
      "/camera_0/image_raw",
      "/ackermann_curvature_drive",
      "/car_status",
      "/joystick",
      "/imu",
      "/odom"
    };
    
    available_topics_ = {
      "/scan",
      "/camera_0/image_raw",
      "/ackermann_curvature_drive",
      "/car_status",
      "/joystick",
      "/imu",
      "/odom",
      "/tf",
      "/tf_static"
    };
    
    topic_buttons_.clear();
    
    for (const auto& topic : available_topics_) {
      QPushButton* topic_btn = new QPushButton(QString::fromStdString(topic));
      topic_btn->setFont(font);
      topic_btn->setCheckable(true);
      
      // Check if topic is in selected list
      bool is_selected = std::find(selected_topics_.begin(), 
                                   selected_topics_.end(), 
                                   topic) != selected_topics_.end();
      topic_btn->setChecked(is_selected);
      
      connect(topic_btn, SIGNAL(clicked()), this, SLOT(ToggleTopicRecording()));
      topic_buttons_.push_back(topic_btn);
      topics_layout->addWidget(topic_btn);
    }
    
    topics_layout->addStretch();
    
    recorder_layout->addWidget(topics_container);
    recorder_widget_->setLayout(recorder_layout);
    
    // Don't add tab initially, wait for recorder node
    // tab_widget_->addTab(recorder_widget_, tr("Recorder"));
  }

  main_layout_ = new QVBoxLayout(this);
  main_layout_->setContentsMargins(5, 5, 5, 5);  // Minimal margins
  main_layout_->setSpacing(5);  // Minimal spacing between elements
  setLayout(main_layout_);
  main_layout_->addLayout(top_bar, 0);  // Top bar gets minimal space
  main_layout_->addWidget(tab_widget_, 1);  // Tab widget gets most space (stretch factor 1)
  
  // Add disk space indicator at the bottom
  disk_space_bar_ = new DiskSpaceBar();
  main_layout_->addWidget(disk_space_bar_, 0);  // Bottom bar gets minimal space

  connect(close_button, SIGNAL(clicked()), this, SLOT(closeWindow()));

  QTimer* ip_update_timer = new QTimer(this);
  connect(ip_update_timer, SIGNAL(timeout()), this, SLOT(UpdateIP()));
  ip_update_timer->start(1000);
  UpdateIP();

  connect(this,
          SIGNAL(UpdateStatusSignal(int, float, bool, bool, bool, bool, float, float)),
          SLOT(UpdateStatusSlot(int, float, bool, bool, bool, bool, float, float)));
  
  connect(this,
          SIGNAL(UpdateCameraSignal(const QPixmap&)),
          SLOT(UpdateCameraSlot(const QPixmap&)));
  
  connect(this,
          SIGNAL(UpdateRecordingStatusSignal(bool)),
          SLOT(UpdateRecordingStatusSlot(bool)));
  
  connect(this,
          SIGNAL(UpdateRecordingStateSignal(Led::RecordingState)),
          SLOT(UpdateRecordingStateSlot(Led::RecordingState)));

  connect(this,
          SIGNAL(UpdateAvailableTopicsSignal(const std::vector<std::string>&)),
          SLOT(UpdateAvailableTopicsSlot(const std::vector<std::string>&)));
}

MainWindow::~MainWindow() {
  // Clean shutdown - ensure Qt widgets are properly cleaned up
  // The main thread should handle ROS cleanup before destroying the GUI
}

std::vector<std::string> Split(const std::string& s) {
  std::vector<std::string> words;
  std::string str;
  for (const char c : s) {
    if (c == ' ' && !str.empty()) {
      words.push_back(str);
      str = "";
    } else {
      str += c;
    }
  }
  if (!str.empty()) words.push_back(str);
  return words;
}

void Exec(const string& cmd) {
  if (cmd.empty()) return;
  printf("Executing: %s\n", cmd.c_str());
  const int pid = fork();
  if (pid == 0) {
    if (execl("/bin/bash", "bash", "-c", cmd.c_str(), NULL) == -1) {
      perror("Error executing command");
      exit(1);
    }
    fprintf(stderr, "ERROR: Reached unreachable statement\n");
  }
}

void MainWindow::StartCar() {
  Exec("cd \"" + GetWorkspaceDir() + "\" && airfield project up teleop");
}

void MainWindow::StartRos() {
  Exec("/usr/bin/screen -mdS roscore roscore");
}

void MainWindow::StartCamera() {
  Exec("roslaunch astra_camera astra.launch > /dev/null &");
}

void MainWindow::closeWindow() {
  QApplication::quit();
}

void MainWindow::UpdateIP() {
  const string s = GetWifiAndWgIPs();
  ipaddr_label_->setText(QString::fromUtf8(s.c_str()));
  
  // Update disk space
  struct statvfs stat;
  if (statvfs("/home", &stat) == 0) {
    float total_gb = (stat.f_blocks * stat.f_frsize) / (1024.0 * 1024.0 * 1024.0);
    float used_gb = ((stat.f_blocks - stat.f_bavail) * stat.f_frsize) / (1024.0 * 1024.0 * 1024.0);
    disk_space_bar_->UpdateDiskSpace(used_gb, total_gb);
  }
  
  UpdateAirfieldConfigurations();
}

void MainWindow::UpdateStatus(int mode, 
                              float battery,
                              bool drive_okay,
                              bool lidar_okay,
                              bool joystick_okay,
                              bool imu_okay,
                              float throttle,
                              float steering) {
  UpdateStatusSignal(
      mode, battery, drive_okay, lidar_okay, joystick_okay, imu_okay, throttle, steering);
}

void MainWindow::UpdateCamera(const QPixmap& image) {
  UpdateCameraSignal(image);
}

void MainWindow::UpdateStatusSlot(int mode,
                                  float battery,
                                  bool vesc_okay,
                                  bool lidar_okay,
                                  bool joystick_okay,
                                  bool imu_okay,
                                  float throttle,
                                  float steering) {
  QString drive_text;
  QString drive_style;
  if (!vesc_okay) {
    drive_text = "Drive: No VESC";
    drive_style = "color: #666666;";
  } else {
    switch (mode) {
      case 0:
        drive_text = "Drive: Disarmed";
        drive_style = "color: #B36B00;";
        break;
      case 1:
        drive_text = "Drive: Manual";
        drive_style = "color: #0066CC;";
        break;
      case 2:
        drive_text = "Drive: Auto";
        drive_style = "color: #008800;";
        break;
      case 3:
        drive_text = "Drive: Auto (Cont)";
        drive_style = "color: #008800;";
        break;
      default:
        drive_text = "Drive: Unknown";
        drive_style = "color: #CC0000;";
        break;
    }
  }
  status_label_->setText(drive_text);
  status_label_->setStyleSheet(drive_style);

  if (!vesc_okay || battery < 6.0f) {
    has_battery_sample_ = false;
    battery_bar_->SetCharge(0.0f, false);
    battery_label_->setText("--V / --");
  } else {
    const double now_s = MonotonicSeconds();
    if (!has_battery_sample_) {
      has_battery_sample_ = true;
      smoothed_voltage_ = battery;
      battery_start_time_s_ = now_s;
      battery_start_soc_ = Estimate3SLipoSocPct(battery);
    } else {
      smoothed_voltage_ = 0.15f * battery + 0.85f * smoothed_voltage_;
    }

    const float soc = Estimate3SLipoSocPct(smoothed_voltage_);
    constexpr float kBaselineFullRuntimeMin = 90.0f;
    const float baseline_rate = 100.0f / kBaselineFullRuntimeMin;
    float effective_rate = baseline_rate;
    const double elapsed_min = (now_s - battery_start_time_s_) / 60.0;
    const float soc_drop = battery_start_soc_ - soc;
    if (elapsed_min >= 3.0 && soc_drop >= 2.0f) {
      const float observed_rate = std::max(
          0.3f,
          std::min(5.0f, soc_drop / static_cast<float>(elapsed_min)));
      const float weight = static_cast<float>(std::min(1.0, elapsed_min / 15.0));
      effective_rate = weight * observed_rate + (1.0f - weight) * baseline_rate;
    }
    const float est_minutes = (effective_rate > 0.0f) ? (soc / effective_rate) : 0.0f;

    battery_bar_->SetCharge(soc, true);
    battery_label_->setText(
        QString("%1V / %2")
            .arg(smoothed_voltage_, 0, 'f', 1)
            .arg(FormatRemainingTime(est_minutes)));
  }

  drive_led_->SetStatus(vesc_okay);
  lidar_led_->SetStatus(lidar_okay);
  joystick_led_->SetStatus(joystick_okay);
  imu_led_->SetStatus(imu_okay);
  throttle_status_->SetValue(throttle);
  steering_status_->SetValue(-steering);
}

void MainWindow::UpdateCameraSlot(const QPixmap& image) {
  camera_display_->UpdateImage(image);
}

void MainWindow::RebuildConfigurationButtons(const vector<string>& plans) {
  if (plans == config_names_ || !config_buttons_layout_) {
    return;
  }

  QLayoutItem* item = nullptr;
  while ((item = config_buttons_layout_->takeAt(0)) != nullptr) {
    if (QWidget* w = item->widget()) {
      delete w;
    }
    delete item;
  }
  config_buttons_.clear();
  config_names_ = plans;

  QFont btn_font("Arial", 15);
  QSizePolicy btn_policy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  for (const string& plan : config_names_) {
    QPushButton* config_button = new QPushButton(QString::fromStdString(plan));
    config_button->setFont(btn_font);
    config_button->setMinimumHeight(44);
    config_button->setSizePolicy(btn_policy);
    config_button->setCheckable(true);
    config_button->setFocusPolicy(Qt::NoFocus);
    connect(config_button, SIGNAL(clicked()), this, SLOT(StartAirfieldConfiguration()));
    config_buttons_.push_back(config_button);
    config_buttons_layout_->addWidget(config_button);
  }
  config_buttons_layout_->addStretch();
}

void MainWindow::UpdateAirfieldConfigurations() {
  QJsonObject resp;
  if (SendPlanControlRequest(QJsonObject{{"action", "status"}}, &resp) &&
      resp.value("ok").toBool()) {
    vector<string> plans;
    const QJsonArray plans_arr = resp.value("plans").toArray();
    for (const QJsonValue& val : plans_arr) {
      const string name = val.toString().toStdString();
      if (!name.empty()) {
        plans.push_back(name);
      }
    }
    RebuildConfigurationButtons(plans);

    running_configs_.clear();
    const QJsonArray running_arr = resp.value("running").toArray();
    for (const QJsonValue& val : running_arr) {
      const string name = val.toString().toStdString();
      if (!name.empty()) {
        running_configs_.push_back(name);
      }
    }

    UpdateVncIndicator(
        resp.value("vnc_running").toBool(),
        resp.value("vnc_port").toInt(),
        resp.value("vnc_starting").toBool(),
        true);

    config_busy_ = resp.value("busy").toBool();
    const QString busy_action = resp.value("busy_action").toString();
    const QString last_error = resp.value("last_error").toString();

    for (size_t i = 0; i < config_buttons_.size(); ++i) {
      const bool is_running =
          std::find(running_configs_.begin(), running_configs_.end(), config_names_[i]) !=
          running_configs_.end();
      config_buttons_[i]->setChecked(is_running);
      config_buttons_[i]->setEnabled(!config_busy_);
      QString text = QString::fromStdString(config_names_[i]);
      if (is_running) {
        text += " (Running)";
      }
      config_buttons_[i]->setText(text);
    }

    stop_config_button_->setEnabled(!config_busy_ && !running_configs_.empty());
    if (config_status_label_) {
      if (config_busy_) {
        config_status_label_->setText("Busy: " + busy_action);
      } else if (!last_error.isEmpty()) {
        config_status_label_->setText("Error: " + last_error);
      } else if (!running_configs_.empty()) {
        QStringList running_list;
        for (const string& name : running_configs_) {
          running_list << QString::fromStdString(name);
        }
        config_status_label_->setText("Running: " + running_list.join(", "));
      } else {
        config_status_label_->setText("Idle (no plan running)");
      }
    }
    return;
  }

  // Fallback when host plan-control daemon socket is unavailable
  const vector<string> plans = DiscoverLocalAirfieldPlans();
  RebuildConfigurationButtons(plans);

  const bool in_container = !qgetenv("IN_AIRFIELD_CONTAINER").isEmpty();
  const bool vnc_open = ProbeLocalPort(5909);
  UpdateVncIndicator(vnc_open, vnc_open ? 5909 : 0, false, !in_container);
  if (in_container) {
    running_configs_.clear();
    config_busy_ = false;
    for (size_t i = 0; i < config_buttons_.size(); ++i) {
      config_buttons_[i]->setChecked(false);
      config_buttons_[i]->setEnabled(false);
      config_buttons_[i]->setText(QString::fromStdString(config_names_[i]));
    }
    stop_config_button_->setEnabled(false);
    if (config_status_label_) {
      config_status_label_->setText(
          "Host plan controller offline\n(start roboracer-plan-control.service)");
    }
    return;
  }

  QProcess process;
  process.start("tmux", QStringList() << "list-sessions" << "-F" << "#{session_name}");
  process.waitForFinished(1000);
  vector<string> tmux_sessions;
  if (process.exitCode() == 0) {
    const QString output = process.readAllStandardOutput();
    const QStringList lines = output.split('\n', Qt::SkipEmptyParts);
    for (const QString& line : lines) {
      tmux_sessions.push_back(line.trimmed().toStdString());
    }
  }

  running_configs_.clear();
  for (const string& plan : config_names_) {
    if (std::find(tmux_sessions.begin(), tmux_sessions.end(), plan) != tmux_sessions.end()) {
      running_configs_.push_back(plan);
    }
  }
  config_busy_ = false;
  for (size_t i = 0; i < config_buttons_.size(); ++i) {
    const bool is_running =
        std::find(running_configs_.begin(), running_configs_.end(), config_names_[i]) !=
        running_configs_.end();
    config_buttons_[i]->setChecked(is_running);
    config_buttons_[i]->setEnabled(true);
    QString text = QString::fromStdString(config_names_[i]);
    if (is_running) {
      text += " (Running)";
    }
    config_buttons_[i]->setText(text);
  }
  stop_config_button_->setEnabled(!running_configs_.empty());
  if (config_status_label_) {
    if (!running_configs_.empty()) {
      QStringList running_list;
      for (const string& name : running_configs_) {
        running_list << QString::fromStdString(name);
      }
      config_status_label_->setText("Running (direct mode): " + running_list.join(", "));
    } else {
      config_status_label_->setText("Idle (direct mode)");
    }
  }
}

void MainWindow::StartAirfieldConfiguration() {
  QPushButton* button = qobject_cast<QPushButton*>(sender());
  if (!button) return;

  for (size_t i = 0; i < config_buttons_.size(); ++i) {
    if (config_buttons_[i] != button) {
      continue;
    }
    const string plan = config_names_[i];
    const bool already_running =
        std::find(running_configs_.begin(), running_configs_.end(), plan) !=
        running_configs_.end();
    if (plan == "car_calibration") {
      button->setChecked(already_running);
      QMessageBox msg_box(this);
      msg_box.setIcon(QMessageBox::Information);
      msg_box.setWindowTitle("Terminal Required");
      msg_box.setText(
          "car_calibration runs an interactive calibration script and must be launched from a terminal (e.g. over SSH):\n\n"
          "  cd ~/roboracer_ws\n"
          "  airfield project down\n"
          "  airfield project up car_calibration");
      msg_box.setStandardButtons(QMessageBox::Ok);
      QFont msg_font("Arial", 14);
      msg_box.setFont(msg_font);
      if (QAbstractButton* ok_btn = msg_box.button(QMessageBox::Ok)) {
        ok_btn->setFont(msg_font);
        ok_btn->setMinimumSize(100, 48);
      }
      msg_box.exec();
      return;
    }
    if (already_running) {
      button->setChecked(true);
      if (tab_widget_) {
        tab_widget_->setCurrentIndex(0);
      }
      return;
    }

    QJsonObject req;
    req["action"] = "start";
    req["plan"] = QString::fromStdString(plan);
    req["caller_display"] = QString::fromStdString(GetCallerDisplay());

    QJsonObject resp;
    if (SendPlanControlRequest(req, &resp)) {
      if (resp.value("ok").toBool()) {
        config_busy_ = true;
        for (QPushButton* btn : config_buttons_) {
          btn->setEnabled(false);
        }
        stop_config_button_->setEnabled(false);
        if (config_status_label_) {
          config_status_label_->setText(
              QString("Starting %1...").arg(QString::fromStdString(plan)));
        }
        if (tab_widget_) {
          tab_widget_->setCurrentIndex(0);
        }
      } else {
        button->setChecked(false);
        if (config_status_label_) {
          config_status_label_->setText("Error: " + resp.value("error").toString());
        }
      }
      return;
    }

    if (qgetenv("IN_AIRFIELD_CONTAINER").isEmpty()) {
      const string ws = GetWorkspaceDir();
      const string cmd =
          "cd \"" + ws + "\" && PATH=\"$HOME/.local/bin:$PATH\" "
          "airfield project down --timeout 20 && "
          "airfield project up --no-launch \"" + plan + "\" && "
          "tmuxinator start -p \"" + ws + "/.airfield/" + plan + ".tmuxinator.yml\" --no-attach";
      Exec(cmd);
      if (config_status_label_) {
        config_status_label_->setText(
            QString("Starting %1...").arg(QString::fromStdString(plan)));
      }
      if (tab_widget_) {
        tab_widget_->setCurrentIndex(0);
      }
      return;
    }

    button->setChecked(false);
    if (config_status_label_) {
      config_status_label_->setText(
          "Host plan controller offline\n(start roboracer-plan-control.service)");
    }
    return;
  }
}

void MainWindow::StopAirfieldConfiguration() {
  QJsonObject resp;
  if (SendPlanControlRequest(QJsonObject{{"action", "stop"}}, &resp)) {
    if (resp.value("ok").toBool()) {
      config_busy_ = true;
      for (QPushButton* btn : config_buttons_) {
        btn->setEnabled(false);
      }
      stop_config_button_->setEnabled(false);
      if (config_status_label_) {
        config_status_label_->setText("Stopping...");
      }
    } else if (config_status_label_) {
      config_status_label_->setText("Error: " + resp.value("error").toString());
    }
    return;
  }

  if (qgetenv("IN_AIRFIELD_CONTAINER").isEmpty()) {
    const string ws = GetWorkspaceDir();
    Exec("cd \"" + ws + "\" && PATH=\"$HOME/.local/bin:$PATH\" airfield project down --timeout 20");
    if (config_status_label_) {
      config_status_label_->setText("Stopping...");
    }
    return;
  }

  if (config_status_label_) {
    config_status_label_->setText(
        "Host plan controller offline\n(start roboracer-plan-control.service)");
  }
}

void MainWindow::UpdateVncIndicator(bool running, int port, bool starting, bool can_start) {
  if (!vnc_led_ || !vnc_label_ || !start_vnc_button_) {
    return;
  }
  vnc_led_->SetStatus(running);
  if (running) {
    vnc_label_->setText(QString("VNC\n:%1").arg(port > 0 ? port : 5909));
    start_vnc_button_->setVisible(false);
  } else {
    vnc_label_->setText(starting ? "VNC\nStarting" : "VNC\nOff");
    start_vnc_button_->setVisible(true);
    start_vnc_button_->setEnabled(can_start && !starting);
    start_vnc_button_->setText(starting ? "Starting..." : "Start VNC");
  }
}

void MainWindow::StartVncServer() {
  QJsonObject resp;
  if (SendPlanControlRequest(QJsonObject{{"action", "start_vnc"}}, &resp)) {
    if (resp.value("ok").toBool()) {
      if (resp.value("already_running").toBool()) {
        UpdateVncIndicator(true, resp.value("vnc_port").toInt(), false, true);
      } else {
        UpdateVncIndicator(false, 0, true, true);
      }
    } else if (config_status_label_) {
      config_status_label_->setText("VNC Error: " + resp.value("error").toString());
    }
    return;
  }

  if (qgetenv("IN_AIRFIELD_CONTAINER").isEmpty()) {
    const string ws = GetWorkspaceDir();
    Exec("cd \"" + ws + "\" && PATH=\"$HOME/.local/bin:$PATH\" "
         "airfield package cmd vnc -- bash -lc '$HOME/roboracer_ws/scripts/vnc'");
    UpdateVncIndicator(false, 0, true, true);
  }
}

void MainWindow::UpdateRecordingStatus(bool recording) {
  UpdateRecordingStatusSignal(recording);
}

void MainWindow::UpdateRecordingStatusSlot(bool recording) {
  if (recording_led_) {
    recording_led_->SetStatus(recording);
  }
}

void MainWindow::UpdateRecordingState(Led::RecordingState state) {
  UpdateRecordingStateSignal(state);
}

void MainWindow::UpdateRecordingStateSlot(Led::RecordingState state) {
  if (recording_led_) {
    if (state == Led::INACTIVE) {
      recording_led_->setVisible(false);
      // Remove Recorder tab if present
      int index = tab_widget_->indexOf(recorder_widget_);
      if (index != -1) {
        tab_widget_->removeTab(index);
      }
    } else {
      recording_led_->setVisible(true);
      recording_led_->SetRecordingState(state);
      // Add Recorder tab if not present
      if (tab_widget_->indexOf(recorder_widget_) == -1) {
        tab_widget_->addTab(recorder_widget_, tr("Recorder"));
      }
    }
  }
}

void MainWindow::UpdateAvailableTopics(const std::vector<std::string>& topics) {
  UpdateAvailableTopicsSignal(topics);
}

void MainWindow::UpdateAvailableTopicsSlot(const std::vector<std::string>& topics) {
  // Check if topics actually changed to avoid unnecessary rebuilds
  if (topics == available_topics_) return;
  
  available_topics_ = topics;
  
  // Get layout to update buttons
  if (!recorder_widget_) return;
  QVBoxLayout* recorder_layout = qobject_cast<QVBoxLayout*>(recorder_widget_->layout());
  if (!recorder_layout || recorder_layout->count() < 2) return;
  
  QWidget* topics_container = recorder_layout->itemAt(1)->widget();
  if (!topics_container) return;
  
  QVBoxLayout* topics_layout = qobject_cast<QVBoxLayout*>(topics_container->layout());
  if (!topics_layout) return;
  
  // Clear existing buttons
  QLayoutItem* item;
  while ((item = topics_layout->takeAt(0)) != nullptr) {
    delete item->widget();
    delete item;
  }
  topic_buttons_.clear();
  
  // Add new buttons
  QFont font("Arial");
  font.setPointSize(20);
  
  for (const auto& topic : available_topics_) {
    QPushButton* topic_btn = new QPushButton(QString::fromStdString(topic));
    topic_btn->setFont(font);
    topic_btn->setCheckable(true);
    
    // Check if topic is in selected list
    bool is_selected = std::find(selected_topics_.begin(), 
                                 selected_topics_.end(), 
                                 topic) != selected_topics_.end();
    topic_btn->setChecked(is_selected);
    
    connect(topic_btn, SIGNAL(clicked()), this, SLOT(ToggleTopicRecording()));
    topic_buttons_.push_back(topic_btn);
    topics_layout->addWidget(topic_btn);
  }
  
  topics_layout->addStretch();
}

void MainWindow::ToggleTopicRecording() {
  QPushButton* button = qobject_cast<QPushButton*>(sender());
  if (!button) return;
  
  // Find which topic was toggled
  for (size_t i = 0; i < topic_buttons_.size(); ++i) {
    if (topic_buttons_[i] == button) {
      std::string topic = available_topics_[i];
      
      // Update selected topics list
      auto it = std::find(selected_topics_.begin(), selected_topics_.end(), topic);
      if (button->isChecked()) {
        if (it == selected_topics_.end()) {
          selected_topics_.push_back(topic);
        }
      } else {
        if (it != selected_topics_.end()) {
          selected_topics_.erase(it);
        }
      }
      
      // TODO: Publish updated topic list to recorder node
      UpdateTopicsToRecord();
      break;
    }
  }
}

void MainWindow::UpdateTopicsToRecord() {
  // This will be called when topics are toggled
  // For now, we'll log the change
  std::string topics_str = "Selected topics: ";
  for (const auto& topic : selected_topics_) {
    topics_str += topic + ", ";
  }
  printf("%s\n", topics_str.c_str());
  
  // TODO: Publish to /recorder/set_topics topic
}

}  // namespace ut_automata_gui
