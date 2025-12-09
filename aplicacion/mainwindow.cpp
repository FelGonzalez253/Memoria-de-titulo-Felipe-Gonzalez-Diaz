#include "mainwindow.h"
#include "./ui_mainwindow.h"

#include <QToolBar>
#include <QAction>
#include <QWidget>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QStatusBar>
#include <QKeySequence>
#include <QResizeEvent>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QPainter>
#include <QColor>
#include <QPushButton>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QTextStream>
#include <QRegularExpression>
#include <QInputDialog>
#include <QImageReader>
#include <QDir>
#include <limits>
#include <QDebug>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <opencv2/imgproc.hpp>


static QImage matToQImage(const cv::Mat &mat)
{
    switch (mat.type()) {
        case CV_8UC3: {
            cv::Mat rgb;
            cv::cvtColor(mat, rgb, cv::COLOR_BGR2RGB);
            return QImage(rgb.data, rgb.cols, rgb.rows, rgb.step, QImage::Format_RGB888).copy();
        }
        case CV_8UC1:
            return QImage(mat.data, mat.cols, mat.rows, mat.step, QImage::Format_Grayscale8).copy();
        default:
            break;
    }
    return {};
}

MainWindow::MainWindow(rclcpp::Node::SharedPtr node, QWidget *parent)
     : QMainWindow(parent)
     , ui(std::make_unique<Ui::MainWindow>())
     , node_(std::move(node))
     , tf_buffer_(node_->get_clock())
     , tf_listener_(tf_buffer_)
{
    ui->setupUi(this);
    setWindowTitle("App turtlebot3:)");

    // ROS2 pubs/subs: cmd_vel y odom respectivamente
    pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    sub_odom_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg){
          const auto &lv = msg->twist.twist.linear;
          const auto &av = msg->twist.twist.angular;

          if (vel_odom_label_) {
              vel_odom_label_->setText(
                  QString("Vel. odom  lin:[%1 %2 %3]  ang:[%4 %5 %6]")
                      .arg(lv.x, 0, 'f', 3).arg(lv.y, 0, 'f', 3).arg(lv.z, 0, 'f', 3)
                      .arg(av.x, 0, 'f', 3).arg(av.y, 0, 'f', 3).arg(av.z, 0, 'f', 3));
          }
      });

    // conexión de las teclas AWSDX con el movimiento del robot
    auto mk = [this](int key, auto slot){
        auto *sc = new QShortcut(QKeySequence(key), this);
        connect(sc, &QShortcut::activated, this, slot);
    };
    mk(Qt::Key_W, &MainWindow::onForward);
    mk(Qt::Key_X, &MainWindow::onBackward);
    mk(Qt::Key_A, &MainWindow::onTurnLeft);
    mk(Qt::Key_D, &MainWindow::onTurnRight);
    mk(Qt::Key_S, &MainWindow::onStop);

    // Barra superior con los estados del robot o "salud"
    auto *healthBar = addToolBar("Salud");
    healthBar->setMovable(false);
    healthBar->setFloatable(false);

    auto *title = new QLabel("<b>Salud</b>  |  ");
    batt_label_  = new QLabel("Batería: --");
    lidar_label_ = new QLabel("LIDAR: --");
    imu_label_   = new QLabel("IMU: --");

    lidar_label_->setStyleSheet("color:gray");
    imu_label_->setStyleSheet("color:gray");

    healthBar->addWidget(title);
    healthBar->addSeparator();
    healthBar->addWidget(batt_label_);
    healthBar->addSeparator();
    healthBar->addWidget(lidar_label_);
    healthBar->addSeparator();
    healthBar->addWidget(imu_label_);

    // -------------------------
    // Contenido central: TODO en una sola pestaña
    // -------------------------
    tabs_ = new QTabWidget(this);

    auto *mainPage   = new QWidget(tabs_);
    auto *mainLayout = new QHBoxLayout(mainPage);
    mainLayout->setContentsMargins(6, 6, 6, 6);

    // Columna izquierda: mapa grande
    auto *leftLayout = new QVBoxLayout();
    map_label_ = new QLabel(mainPage);
    map_label_->setAlignment(Qt::AlignCenter);
    map_label_->setStyleSheet("background-color:#111;");
    map_label_->setMinimumSize(QSize(400, 400));
    map_label_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    map_label_->setAttribute(Qt::WA_TransparentForMouseEvents, false);
    map_label_->setMouseTracking(true);
    map_label_->setCursor(Qt::CrossCursor);
    map_label_->setFocusPolicy(Qt::StrongFocus);
    map_label_->installEventFilter(this);
    leftLayout->addWidget(map_label_, 1);

    mainLayout->addLayout(leftLayout, 3); // mapa ocupa más ancho

    // Columna derecha: cámara + POIs
    auto *rightLayout = new QVBoxLayout();

    // Cámara
    video_label_ = new QLabel(mainPage);
    video_label_->setAlignment(Qt::AlignCenter);
    video_label_->setStyleSheet("background-color:#000;");
    video_label_->setMinimumSize(QSize(320, 240));
    video_label_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    rightLayout->addWidget(video_label_, 0);

    // Panel de puntos de interés
    auto *poiPanel = new QWidget(mainPage);
    auto *poiLay   = new QVBoxLayout(poiPanel);
    poiLay->setContentsMargins(8, 0, 0, 0);

    auto *poiTitle = new QLabel("<b>Puntos de interés</b>", poiPanel);
    poi_list_       = new QListWidget(poiPanel);
    poi_list_->setMinimumWidth(220);
    poi_list_->setSelectionMode(QAbstractItemView::SingleSelection);
    poi_list_->setSelectionBehavior(QAbstractItemView::SelectRows);

    btn_poi_remove_ = new QPushButton("Quitar seleccionado", poiPanel);
    btn_poi_clear_  = new QPushButton("Limpiar todo", poiPanel);
    btn_poi_remove_->setEnabled(false); // arranca inhabilitado

    connect(btn_poi_remove_, &QPushButton::clicked, this, &MainWindow::onPoiRemove);
    connect(btn_poi_clear_,  &QPushButton::clicked, this, &MainWindow::onPoiClear);
    connect(poi_list_, &QListWidget::itemSelectionChanged, this, [this](){
        const bool hasSel = poi_list_ && poi_list_->currentRow() >= 0;
        if (btn_poi_remove_) btn_poi_remove_->setEnabled(hasSel);
    });

    poiLay->addWidget(poiTitle);
    poiLay->addWidget(poi_list_, 1);
    poiLay->addWidget(btn_poi_remove_);
    poiLay->addWidget(btn_poi_clear_);
    
    // Botones para patrulla
    btn_patrol_start_ = new QPushButton("Iniciar patrulla", poiPanel);
    btn_patrol_stop_  = new QPushButton("Detener patrulla", poiPanel);
    btn_patrol_stop_->setEnabled(false);

    poiLay->addWidget(btn_patrol_start_);
    poiLay->addWidget(btn_patrol_stop_);

    connect(btn_patrol_start_, &QPushButton::clicked,
            this, &MainWindow::onPatrolStart);
    connect(btn_patrol_stop_, &QPushButton::clicked,
            this, &MainWindow::onPatrolStop);

    rightLayout->addWidget(poiPanel, 1);

    mainLayout->addLayout(rightLayout, 2);

    mainPage->setLayout(mainLayout);
    tabs_->addTab(mainPage, "Principal");
    setCentralWidget(tabs_);

    // Barra inferior: contiene posición, ángulo y velocidad
    auto *sb = statusBar();
    sb->setSizeGripEnabled(false);

    help_label_     = new QLabel("W(+lin) X(-lin) A(+ang) D(-ang) S(Stop) | step lin=0.05, ang=0.05");
    vel_cmd_label_  = new QLabel("Vel. cmd  lin:[0.000 0.000 0.000]  ang:[0.000 0.000 0.000]");
    vel_odom_label_ = new QLabel("Vel. odom lin:[-- -- --]  ang:[-- -- --]");
    pose_label_     = new QLabel("x:--  y:--  yaw:--°");
    fps_label_      = new QLabel("FPS: --");

    auto setSmall = [](QLabel *l){
        l->setStyleSheet("font-size:11px; padding-left:8px; padding-right:8px;");
    };
    setSmall(help_label_);
    setSmall(vel_cmd_label_);
    setSmall(vel_odom_label_);
    setSmall(pose_label_);
    setSmall(fps_label_);

    sb->addPermanentWidget(help_label_, 1);
    sb->addPermanentWidget(vel_cmd_label_, 2);
    sb->addPermanentWidget(vel_odom_label_, 2);
    sb->addPermanentWidget(pose_label_, 1);
    sb->addPermanentWidget(fps_label_, 0);

    // Subscripciones para saber los estados del robot o "salud"
    sub_batt_ = node_->create_subscription<sensor_msgs::msg::BatteryState>(
        "/battery_state", 10,
        [this](const sensor_msgs::msg::BatteryState::SharedPtr msg){
            last_batt_.restart();
            constexpr double VMIN = 11.0, VMAX = 11.4;
            const double v = msg->voltage;
            double pct = 100.0 * (v - VMIN) / (VMAX - VMIN);
            if (std::isnan(pct) || std::isinf(pct)) pct = 0.0;
            pct = std::max(0.0, std::min(100.0, pct));
            const int ipct = static_cast<int>(std::round(pct));
            batt_label_->setText(QString("Batería: %1% (V=%2)").arg(ipct).arg(v, 0, 'f', 2));
            batt_label_->setStyleSheet(ipct < 10 ? "color:red" : (ipct < 20 ? "color:orange" : "color:green"));
        });

    auto sensor_qos = rclcpp::SensorDataQoS();
    sub_scan_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", sensor_qos,
        [this](const sensor_msgs::msg::LaserScan::SharedPtr){
            last_lidar_.restart();
            lidar_label_->setText("LIDAR: OK");
            lidar_label_->setStyleSheet("color:green");
        });
    sub_imu_ = node_->create_subscription<sensor_msgs::msg::Imu>(
        "/imu", sensor_qos,
        [this](const sensor_msgs::msg::Imu::SharedPtr){
            last_imu_.restart();
            imu_label_->setText("IMU: OK");
            imu_label_->setStyleSheet("color:green");
        });

    // Subscripción a la cámara
    fps_timer_.start();
    last_video_update_.start();   // para throttling de refresco de la vista de cámara
    image_sub_ = image_transport::create_subscription(
        node_.get(),
        camera_base_topic_,
        std::bind(&MainWindow::onImage, this, std::placeholders::_1),
        camera_transport_
    );

    // Suscripción al mapa
    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    sub_map_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos,
        std::bind(&MainWindow::onMap, this, std::placeholders::_1));
        
    // Cliente de acción para Nav2 (NavigateToPose)
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(
        node_,
        "navigate_to_pose"
    );

    // Timers ROS2
    spin_timer_.setInterval(100);
    connect(&spin_timer_, &QTimer::timeout, this, &MainWindow::onSpinOnce);
    spin_timer_.start();
    loadPoisFromFile();

    publish_timer_.setInterval(100); // 10 Hz
    connect(&publish_timer_, &QTimer::timeout, this, &MainWindow::onPublishTick);
}

MainWindow::~MainWindow() = default;

void MainWindow::onSpinOnce() {
    rclcpp::spin_some(node_);

    auto stale = [](QLabel* lab, QElapsedTimer &t){
        if (!lab || !t.isValid()) return;
        if (t.elapsed() > 2500) lab->setStyleSheet("color:gray");
    };
    stale(batt_label_,  last_batt_);
    stale(lidar_label_, last_lidar_);
    stale(imu_label_,   last_imu_);

    // --- Nueva parte: obtener pose del robot en "map" usando TF ---
    try {
        // Última transformación disponible map -> base_link
        auto tf = tf_buffer_.lookupTransform(
            "map",        // frame destino
            "base_link",  // frame origen
            tf2::TimePointZero   // tiempo "más reciente"
        );

        const auto &tr = tf.transform.translation;
        const auto &q  = tf.transform.rotation;

        const double yaw = yawFromQuat(q.x, q.y, q.z, q.w);

        robot_x_ = tr.x;
        robot_y_ = tr.y;
        robot_yaw_ = yaw;
        robot_pose_valid_ = true;

        if (pose_label_) {
            pose_label_->setText(
                QString("x:%1  y:%2  yaw:%3°")
                    .arg(robot_x_,  0, 'f', 3)
                    .arg(robot_y_,  0, 'f', 3)
                    .arg(robot_yaw_ * 180.0/M_PI, 0, 'f', 1));
        }
    } catch (const tf2::TransformException &ex) {
        // Si no hay TF disponible aún, marcamos la pose como no válida
        robot_pose_valid_ = false;
        if (pose_label_) {
            pose_label_->setText("x:--  y:--  yaw:--°");
        }
    }

    // Redibujar el mapa con la flecha del robot en su nueva posición
    updateMapView();
}
//Publicador de velocidad
void MainWindow::onPublishTick() {
    geometry_msgs::msg::Twist msg;
    msg.linear.x  = lin_cmd_;
    msg.linear.y  = 0.0;
    msg.linear.z  = 0.0;
    msg.angular.x = 0.0;
    msg.angular.y = 0.0;
    msg.angular.z = ang_cmd_;
    pub_->publish(msg);

    if (vel_cmd_label_) {
        vel_cmd_label_->setText(
            QString("Vel. cmd  lin:[%1 %2 %3]  ang:[%4 %5 %6]")
                .arg(msg.linear.x,  0, 'f', 3).arg(msg.linear.y, 0, 'f', 3).arg(msg.linear.z, 0, 'f', 3)
                .arg(msg.angular.x, 0, 'f', 3).arg(msg.angular.y, 0, 'f', 3).arg(msg.angular.z, 0, 'f', 3));
    }
}

void MainWindow::onForward()   { lin_cmd_ = clamp(lin_cmd_ + step_lin_, -lin_max_, lin_max_); startPublishingIfNeeded(); }
void MainWindow::onBackward()  { lin_cmd_ = clamp(lin_cmd_ - step_lin_, -lin_max_, lin_max_); startPublishingIfNeeded(); }
void MainWindow::onTurnLeft()  { ang_cmd_ = clamp(ang_cmd_ + step_ang_, -ang_max_, ang_max_); startPublishingIfNeeded(); }
void MainWindow::onTurnRight() { ang_cmd_ = clamp(ang_cmd_ - step_ang_, -ang_max_, ang_max_); startPublishingIfNeeded(); }
void MainWindow::onStop() {
    lin_cmd_ = 0.0;
    ang_cmd_ = 0.0;
    publish_timer_.stop();
    onPublishTick();
}

double MainWindow::yawFromQuat(double x, double y, double z, double w) {
    const double siny_cosp = 2.0 * (w*z + x*y);
    const double cosy_cosp = 1.0 - 2.0 * (y*y + z*z);
    return std::atan2(siny_cosp, cosy_cosp);
}

// Funcion para el video
void MainWindow::onImage(const sensor_msgs::msg::Image::ConstSharedPtr &msg)
{
    // --- Throttling: solo actualizamos la vista si ha pasado suficiente tiempo ---
    if (last_video_update_.isValid()) {
        const qint64 elapsed = last_video_update_.elapsed();
        if (elapsed < video_update_period_ms_) {
            // Saltamos este frame: igual contamos el FPS, pero no reescalamos/dibujamos
            return;
        }
    }
    last_video_update_.restart();

    try {
        cv_bridge::CvImageConstPtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
        } catch (...) {
            cv_ptr = cv_bridge::toCvShare(msg);
        }

        // Convertimos a QImage una sola vez
        last_frame_ = matToQImage(cv_ptr->image);

        if (!last_frame_.isNull() && video_label_) {
            // Escalado rápido (FastTransformation) para bajar carga de CPU
            const QPixmap pix = QPixmap::fromImage(last_frame_)
                                    .scaled(video_label_->size(),
                                            Qt::KeepAspectRatio,
                                            Qt::FastTransformation);
            video_label_->setPixmap(pix);
        }

        // Cálculo de FPS sobre los frames que SÍ mostramos
        const qint64 ms = fps_timer_.restart();
        if (ms > 0 && fps_label_) {
            const double fps = 1000.0 / double(ms);
            fps_label_->setText(QString("FPS: %1").arg(fps, 0, 'f', 1));
        }
    } catch (const std::exception &) {
        if (fps_label_) fps_label_->setText("FPS: --");
    }
}

// Obtiene el mapa desde /map y construye una imagen estilo RViz
void MainWindow::onMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
    map_res_      = msg->info.resolution;
    map_w_        = static_cast<int>(msg->info.width);
    map_h_        = static_cast<int>(msg->info.height);
    map_origin_x_ = msg->info.origin.position.x;
    map_origin_y_ = msg->info.origin.position.y;

    // Imagen en RGB para poder usar colores similares a RViz
    map_image_ = QImage(map_w_, map_h_, QImage::Format_RGB32);

    for (int y = 0; y < map_h_; ++y) {
        // Flip vertical: ROS tiene el (0,0) abajo a la izquierda
        auto *row = reinterpret_cast<QRgb*>(
            map_image_.scanLine(map_h_ - 1 - y)
        );

        for (int x = 0; x < map_w_; ++x) {
            int8_t v = msg->data[y * map_w_ + x];
            QRgb color;

            if (v < 0) {
                // Desconocido → gris oscuro
                color = qRgb(60, 60, 60);
            } else if (v == 0) {
                // Libre → gris muy claro (casi blanco)
                color = qRgb(230, 230, 230);
            } else {
                // Ocupado → negro
                color = qRgb(0, 0, 0);
            }
            row[x] = color;
        }
    }

    map_ready_ = true;
    refreshPoiList();
    updateMapView();
}

void MainWindow::updateMapView()
{
    if (!map_ready_ || !map_label_ || map_image_.isNull())
        return;

    const QRect R = map_label_->contentsRect();
    const QSize I = map_image_.size();

    if (R.width() <= 0 || R.height() <= 0 || I.width() <= 0 || I.height() <= 0)
        return;

    // Escala base para encajar el mapa en el label
    const double base_sx = double(R.width())  / double(I.width());
    const double base_sy = double(R.height()) / double(I.height());
    const double base_s  = std::min(base_sx, base_sy);

    // Zoom (0.2x–5x)
    const double zoom = std::max(0.2, std::min(map_zoom_, 5.0));
    const double s    = base_s * zoom;

    const QSize drawn(
        int(std::round(I.width()  * s)),
        int(std::round(I.height() * s))
    );

    // Escalamos el mapa con NEAREST NEIGHBOR (sin suavizado)
    QImage scaled = map_image_.scaled(
        drawn,
        Qt::KeepAspectRatio,
        Qt::FastTransformation   // mantiene el mapa nítido, sin blur
    );

    // Pixmap del tamaño del área dibujable
    QPixmap pix(R.size());
    pix.fill(Qt::black); // fondo fuera del mapa

    QPainter painter(&pix);

    // Centrar el mapa dentro del label
    const QPoint offset(
        (R.width()  - scaled.width())  / 2,
        (R.height() - scaled.height()) / 2
    );

    painter.drawImage(offset, scaled);

    // --- Dibujar los POIs como flechas ---
    painter.setRenderHint(QPainter::Antialiasing, true);
    QPen pen(Qt::red);
    pen.setWidth(2);
    painter.setPen(pen);
    painter.setBrush(Qt::red);

    for (const auto &poi : pois_map_) {
        QPoint px = mapXYToLabelPx(poi.pos);
        drawArrow(painter, px, poi.yaw);
    }

    // --- Flecha "fantasma" mientras se está colocando un nuevo waypoint ---
    if (placing_poi_) {
        QPen previewPen(QColor(255, 165, 0)); // naranja
        previewPen.setWidth(2);
        painter.setPen(previewPen);
        painter.setBrush(QColor(255, 165, 0));

        QPoint px = mapXYToLabelPx(temp_poi_map_pos_);
        drawArrow(painter, px, temp_poi_yaw_);
    }
    
    // --- Dibujar el robot si tenemos pose válida ---
    if (robot_pose_valid_) {
        QPointF robot_map_xy(robot_x_, robot_y_);
        QPoint robot_px = mapXYToLabelPx(robot_map_xy);

        QPen robotPen(QColor(0, 200, 255)); // celeste
        robotPen.setWidth(3);
        painter.setPen(robotPen);
        painter.setBrush(QColor(0, 200, 255));

        drawArrow(painter, robot_px, robot_yaw_);
    }
    
    painter.end();
    map_label_->setPixmap(pix);
}

// Dibuja una flecha centrada en 'center_px' con yaw en coordenadas del mapa (radianes)
void MainWindow::drawArrow(QPainter &painter, const QPoint &center_px, double yaw_map) const
{
    // En la imagen, el eje Y está invertido → convertimos a yaw de pantalla
    const double yaw_screen = -yaw_map;

    const double len_tip   = 14.0;   // longitud total de la flecha
    const double half_base = 5.0;    // "ancho" de la base

    // Punta de la flecha
    QPointF tip(
        center_px.x() + len_tip * std::cos(yaw_screen),
        center_px.y() + len_tip * std::sin(yaw_screen)
    );

    // Base de la flecha (un poco detrás del centro)
    QPointF base(
        center_px.x() - (len_tip * 0.4) * std::cos(yaw_screen),
        center_px.y() - (len_tip * 0.4) * std::sin(yaw_screen)
    );

    // Vector perpendicular
    QPointF perp(
        -std::sin(yaw_screen),
         std::cos(yaw_screen)
    );

    QPointF left  = base + perp * half_base;
    QPointF right = base - perp * half_base;

    QPolygonF poly;
    poly << tip << left << right;
    painter.drawPolygon(poly);
}

bool MainWindow::eventFilter(QObject *watched, QEvent *event)
{
    if (watched == map_label_) {

        // --- Zoom con la rueda ---
        if (event->type() == QEvent::Wheel) {
            auto *we = static_cast<QWheelEvent*>(event);
            if (!we) return false;

            const int delta = we->angleDelta().y();
            double factor = 1.0;
            if (delta > 0)
                factor = 1.1;        // acercar
            else if (delta < 0)
                factor = 1.0 / 1.1;  // alejar

            map_zoom_ *= factor;
            if (map_zoom_ < 0.2) map_zoom_ = 0.2;
            if (map_zoom_ > 5.0) map_zoom_ = 5.0;

            updateMapView();
            return true;
        }

        // --- Movimiento del mouse: actualizar orientación de la flecha en curso ---
        if (event->type() == QEvent::MouseMove && placing_poi_) {
            auto *me = static_cast<QMouseEvent*>(event);
            if (!me) return false;

            // Posición actual del cursor en coordenadas de mapa
            QPointF curr_map = labelPxToMapXY(me->pos());
            if (std::isnan(curr_map.x()) || std::isnan(curr_map.y())) {
                return true; // fuera del mapa; no actualizamos yaw
            }

            const double dx = curr_map.x() - temp_poi_map_pos_.x();
            const double dy = curr_map.y() - temp_poi_map_pos_.y();

            const double norm2 = dx*dx + dy*dy;
            if (norm2 > 1e-6) {
                temp_poi_yaw_ = std::atan2(dy, dx); // yaw en frame "map"
                updateMapView();
            }
            return true;
        }

        // --- Clicks de ratón ---
        if (event->type() == QEvent::MouseButtonPress) {
            auto *me = static_cast<QMouseEvent*>(event);
            if (!me || !map_ready_ || map_image_.isNull())
                return false;

            // Botón derecho: cancelar o deshacer
            if (me->button() == Qt::RightButton) {
                if (placing_poi_) {
                    placing_poi_ = false;
                    statusBar()->showMessage("Colocación de waypoint cancelada", 1500);
                    updateMapView();
                } else if (!pois_map_.empty()) {
                    pois_map_.pop_back();
                    refreshPoiList();
                    savePoisToFile();
                    updateMapView();
                    statusBar()->showMessage("Último waypoint eliminado", 1500);
                }
                return true;
            }

            // Botón izquierdo: gesto tipo RViz
            if (me->button() == Qt::LeftButton) {

                // Primer click: fijar posición
                if (!placing_poi_) {
                    const QPointF map_xy = labelPxToMapXY(me->pos());

                    if (std::isnan(map_xy.x()) || std::isnan(map_xy.y())) {
                        statusBar()->showMessage("Click fuera del mapa (bandas negras)", 1500);
                        return true;
                    }

                    const double max_x = map_origin_x_ + map_w_ * map_res_;
                    const double max_y = map_origin_y_ + map_h_ * map_res_;
                    const bool inside = (map_xy.x() >= map_origin_x_ && map_xy.x() <= max_x &&
                                         map_xy.y() >= map_origin_y_ && map_xy.y() <= max_y);

                    if (!inside) {
                        statusBar()->showMessage("Click fuera de límites del mapa (en metros)", 1500);
                        return true;
                    }

                    temp_poi_map_pos_ = map_xy;
                    temp_poi_yaw_     = 0.0; // orientacion inicial (se actualizará con el mouse)
                    placing_poi_      = true;

                    statusBar()->showMessage("Mueve el mouse para orientar la flecha y haz click de nuevo para fijar", 4000);
                    updateMapView();
                    return true;
                }

                // Segundo click: fijar orientación y crear POI definitivo
                if (placing_poi_) {
                    // Si por alguna razón no se movió el mouse, temp_poi_yaw_ seguirá siendo 0
                    addPoi(temp_poi_map_pos_, temp_poi_yaw_);
                    placing_poi_ = false;
                    statusBar()->showMessage("Waypoint añadido", 2000);
                    // addPoi ya llama a updateMapView() y savePoisToFile()
                    return true;
                }
            }
        }
    }

    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::addPoi(const QPointF &map_xy, double yaw_rad)
{
    Poi poi;
    poi.pos = map_xy;
    poi.yaw = yaw_rad;

    pois_map_.push_back(poi);

    refreshPoiList();
    updateMapView();
    savePoisToFile();
}

void MainWindow::refreshPoiList()
{
    if (!poi_list_)
        return;

    poi_list_->clear();

    int idx = 0;
    for (const auto &p : pois_map_) {
        const double yaw_deg = p.yaw * 180.0 / M_PI;
        auto *item = new QListWidgetItem(
            QString("#%1  x:%2  y:%3  yaw:%4°")
                .arg(idx)
                .arg(p.pos.x(), 0, 'f', 3)
                .arg(p.pos.y(), 0, 'f', 3)
                .arg(yaw_deg,    0, 'f', 1),
            poi_list_);
        ++idx;
    }
}

void MainWindow::onPoiRemove()
{
    int row = -1;
    if (poi_list_) row = poi_list_->currentRow();
    if (row < 0) {

        row = static_cast<int>(pois_map_.size()) - 1;
    }
    if (row >= 0 && row < static_cast<int>(pois_map_.size())) {
        pois_map_.erase(pois_map_.begin() + row);
        refreshPoiList();
        updateMapView();
        savePoisToFile();
        statusBar()->showMessage("POI eliminado", 1200);
    }
}

void MainWindow::onPoiClear()
{
    pois_map_.clear();
    refreshPoiList();
    updateMapView();
    savePoisToFile();
    statusBar()->showMessage("POIs limpiados", 1200);
}

// Guarda los POIs en un archivo de texto (x y por línea)
void MainWindow::savePoisToFile() const
{
    QFile file(pois_file_path_);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        qWarning() << "No se pudo escribir" << pois_file_path_;
        return;
    }
    QTextStream out(&file);

    // Guardamos x, y y yaw en grados (más legible)
    for (const auto &poi : pois_map_) {
        const double yaw_deg = poi.yaw * 180.0 / M_PI;
        out << poi.pos.x() << " " << poi.pos.y() << " " << yaw_deg << "\n";
    }

    file.close();
}

// Carga los POIs desde el archivo (si existe)
void MainWindow::loadPoisFromFile()
{
    pois_map_.clear();

    QFile file(pois_file_path_);
    if (!file.exists()) {
        return; // nada que cargar
    }
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        qWarning() << "No se pudo leer" << pois_file_path_;
        return;
    }

    QTextStream in(&file);
    while (!in.atEnd()) {
        QString line = in.readLine().trimmed();
        if (line.isEmpty()) continue;

        const QStringList parts = line.split(QRegularExpression("\\s+"),
                                             Qt::SkipEmptyParts);
        if (parts.size() < 2) {
            continue;
        }

        bool okx = false, oky = false, okyaw = false;
        double x = parts[0].toDouble(&okx);
        double y = parts[1].toDouble(&oky);
        double yaw_deg = 0.0;

        if (parts.size() >= 3) {
            yaw_deg = parts[2].toDouble(&okyaw);
        } else {
            okyaw = true; // si no hay, asumimos 0°
        }

        if (okx && oky && okyaw) {
            Poi poi;
            poi.pos = QPointF(x, y);
            poi.yaw = yaw_deg * M_PI / 180.0;
            pois_map_.push_back(poi);
        }
    }

    file.close();

    refreshPoiList();
    updateMapView();
}

void MainWindow::onPatrolStart()
{
    if (pois_map_.empty()) {
        statusBar()->showMessage("No hay puntos de interés para patrullar", 3000);
        return;
    }

    if (!nav_client_) {
        statusBar()->showMessage("Cliente NavigateToPose no inicializado", 3000);
        return;
    }

    if (!nav_client_->wait_for_action_server(std::chrono::seconds(1))) {
        statusBar()->showMessage("Servidor navigate_to_pose no disponible", 3000);
        return;
    }

    // Copiamos los puntos actuales (con posición y yaw)
    patrol_points_ = pois_map_;
    patrol_index_  = 0;
    patrol_active_ = true;

    btn_patrol_start_->setEnabled(false);
    btn_patrol_stop_->setEnabled(true);

    statusBar()->showMessage("Patrulla iniciada", 2000);
    sendPatrolGoal(patrol_index_);
}

void MainWindow::onPatrolStop()
{
    patrol_active_ = false;
    patrol_points_.clear();
    patrol_index_ = 0;

    if (current_goal_) {
        nav_client_->async_cancel_goal(current_goal_);
        current_goal_.reset();
    }

    btn_patrol_start_->setEnabled(true);
    btn_patrol_stop_->setEnabled(false);

    statusBar()->showMessage("Patrulla detenida", 2000);
}

void MainWindow::sendPatrolGoal(std::size_t index)
{
    if (!patrol_active_) {
        return;
    }

    if (index >= patrol_points_.size()) {
        // Patrulla terminada: serializamos el mapa
        patrol_active_ = false;
        btn_patrol_start_->setEnabled(true);
        btn_patrol_stop_->setEnabled(false);
        statusBar()->showMessage("Patrulla completada, serializando mapa...", 3000);

        serializeMapAsync();
        return;
    }

    if (!nav_client_ || !nav_client_->action_server_is_ready()) {
        statusBar()->showMessage("navigate_to_pose no está listo", 3000);
        return;
    }

    const Poi &wp = patrol_points_[index];
    const QPointF &pt = wp.pos;

    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp    = node_->now();

    goal.pose.pose.position.x = pt.x();
    goal.pose.pose.position.y = pt.y();
    goal.pose.pose.position.z = 0.0;

    // Orientación objetivo a partir del yaw guardado en el POI
    const double yaw   = wp.yaw;          // ya está en radianes
    const double half  = yaw * 0.5;
    const double qz    = std::sin(half);
    const double qw    = std::cos(half);

    goal.pose.pose.orientation.x = 0.0;
    goal.pose.pose.orientation.y = 0.0;
    goal.pose.pose.orientation.z = qz;
    goal.pose.pose.orientation.w = qw;

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;

    options.goal_response_callback =
        [this](GoalHandleNav::SharedPtr handle) {
            current_goal_ = handle;
            if (!handle) {
                statusBar()->showMessage("Objetivo rechazado por Nav2", 3000);
            } else {
                statusBar()->showMessage("Objetivo enviado a Nav2", 1500);
            }
        };

    options.result_callback =
        [this](const GoalHandleNav::WrappedResult &result) {
            QString msg;
            switch (result.code) {
                case rclcpp_action::ResultCode::SUCCEEDED:
                    msg = "Objetivo alcanzado";
                    break;
                case rclcpp_action::ResultCode::ABORTED:
                    msg = "Objetivo abortado";
                    break;
                case rclcpp_action::ResultCode::CANCELED:
                    msg = "Objetivo cancelado";
                    break;
                default:
                    msg = "Resultado desconocido";
                    break;
            }
            statusBar()->showMessage(msg, 2000);

            if (!patrol_active_) {
                return;
            }

            // Siguiente waypoint
            patrol_index_++;
            sendPatrolGoal(patrol_index_);
        };

    nav_client_->async_send_goal(goal, options);
}

void MainWindow::serializeMapAsync()
{
    // Armamos el mismo comando que usarías en la terminal
    QString cmd = QString(
        "ros2 service call /slam_toolbox/serialize_map "
        "slam_toolbox/srv/SerializePoseGraph "
        "\"{filename: '%1'}\""
    ).arg(QString::fromStdString(serialized_map_path_));

    // Ejecutamos el comando de forma bloqueante (simple, estilo herramienta interna)
    int ret = std::system(cmd.toStdString().c_str());

    if (ret == 0) {
        statusBar()->showMessage("Mapa serializado automáticamente (comando ros2 OK)", 4000);
    } else {
        statusBar()->showMessage(
            QString("Error al ejecutar serialize_map (código %1)").arg(ret),
            4000
        );
    }
}

// Convierte un punto de píxel a coordenadas de mapa en metros
QPointF MainWindow::labelPxToMapXY(const QPoint &label_px) const
{
    if (!map_label_ || map_image_.isNull() || map_res_ <= 0.0)
        return QPointF(std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::quiet_NaN());

    const QRect  R = map_label_->contentsRect();
    const QSize  I = map_image_.size();

    const double base_sx = double(R.width())  / double(I.width());
    const double base_sy = double(R.height()) / double(I.height());
    const double base_s  = std::min(base_sx, base_sy);
    const double zoom    = std::max(0.2, std::min(map_zoom_, 5.0));
    const double s       = base_s * zoom;

    const QSize  drawn(
        int(std::round(I.width()  * s)),
        int(std::round(I.height() * s))
    );
    const QPoint offset(
        (R.width()  - drawn.width())  / 2,
        (R.height() - drawn.height()) / 2
    );

    // Posición dentro de la imagen dibujada
    QPoint in = label_px - offset;
    if (in.x() < 0 || in.y() < 0 ||
        in.x() >= drawn.width() || in.y() >= drawn.height()) {
        return QPointF(std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::quiet_NaN());
    }

    // Coordenadas de píxel en el QImage
    const double img_x     = double(in.x()) / s;
    const double img_y_pix = double(in.y()) / s;

    // Relación QImage ↔ OccupancyGrid
    const double row = double(map_h_ - 1) - img_y_pix;  // invertimos Y
    const double col = img_x;

    const double wx = map_origin_x_ + (col + 0.5) * map_res_;
    const double wy = map_origin_y_ + (row + 0.5) * map_res_;

    return QPointF(wx, wy);
}

// Convierte coordenadas de mapa a pixel
QPoint MainWindow::mapXYToLabelPx(const QPointF &map_xy) const
{
    if (!map_label_ || map_image_.isNull() || map_res_ <= 0.0)
        return QPoint(0, 0);

    const QRect  R = map_label_->contentsRect();
    const QSize  I = map_image_.size();

    const double base_sx = double(R.width())  / double(I.width());
    const double base_sy = double(R.height()) / double(I.height());
    const double base_s  = std::min(base_sx, base_sy);
    const double zoom    = std::max(0.2, std::min(map_zoom_, 5.0));
    const double s       = base_s * zoom;

    const QSize  drawn(
        int(std::round(I.width()  * s)),
        int(std::round(I.height() * s))
    );
    const QPoint offset(
        (R.width()  - drawn.width())  / 2,
        (R.height() - drawn.height()) / 2
    );

    // Coordenadas de celda en el mapa
    const double col = (map_xy.x() - map_origin_x_) / map_res_ - 0.5;
    const double row = (map_xy.y() - map_origin_y_) / map_res_ - 0.5;

    // Píxeles en el QImage
    const double img_y_pix = double(map_h_ - 1) - row;
    const double img_x     = col;

    const int px = int(std::round(img_x * s));
    const int py = int(std::round(img_y_pix * s));

    return QPoint(offset.x() + px, offset.y() + py);
}

void MainWindow::resizeEvent(QResizeEvent *ev)
{
    QMainWindow::resizeEvent(ev);

    if (video_label_ && !last_frame_.isNull()) {
        video_label_->setPixmap(QPixmap::fromImage(last_frame_)
                                    .scaled(video_label_->size(),
                                            Qt::KeepAspectRatio,
                                            Qt::SmoothTransformation));
    }
    updateMapView();
}

//Funcion para abrir el mapa desde el pc
void MainWindow::onOpenMapFile()
{
    QFileDialog dlg(this, "Abrir mapa");
    dlg.setOption(QFileDialog::DontUseNativeDialog, true);
    dlg.setFileMode(QFileDialog::ExistingFile);
    dlg.setAcceptMode(QFileDialog::AcceptOpen);
    dlg.setDirectory(QDir::homePath());

    QStringList filters;
    filters << "YAML (*.yaml *.yml)"
            << "Imágenes (*.png *.pgm *.jpg *.jpeg *.bmp)"
            << "Todos (*)";
    dlg.setNameFilters(filters);
    dlg.selectNameFilter("YAML (*.yaml *.yml)");

    if (dlg.exec() != QDialog::Accepted) return;
    const QString path = dlg.selectedFiles().value(0);
    if (path.isEmpty()) return;

    bool ok = false;
    if (path.endsWith(".yaml", Qt::CaseInsensitive) || path.endsWith(".yml", Qt::CaseInsensitive)) {
        ok = loadMapFromYaml(path);
    } else {
        double res = 0.05, ox = 0.0, oy = 0.0;
        if (!askResolutionOrigin(this, res, ox, oy)) return;
        ok = loadMapFromImage(path, res, ox, oy, false);  
    }

    if (!ok) {
        QMessageBox::warning(this, "Mapa", "No se pudo cargar el mapa.");
        return;
    }

    int tab_idx = tabs_->indexOf(map_label_->parentWidget());
    if (tab_idx >= 0) tabs_->setCurrentIndex(tab_idx);
    updateMapView();
    statusBar()->showMessage("Mapa cargado desde archivo", 2000);
}

bool MainWindow::loadMapFromYaml(const QString &yaml_path)
{
    QFile f(yaml_path);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) return false;
    QString text = QTextStream(&f).readAll();
    f.close();

    QString image_rel;
    double res = 0.05, ox = 0.0, oy = 0.0, occ = 0.65, fre = 0.196;
    bool negate = false;

    if (!parseYamlKeyImagePath(text, image_rel)) return false;
    parseYamlKeyDouble(text, "resolution", res);
    parseYamlKeyOrigin(text, ox, oy);
    parseYamlKeyBool(text, "negate", negate);
    parseYamlKeyThresh(text, "occupied_thresh", occ);
    parseYamlKeyThresh(text, "free_thresh", fre);

    QFileInfo yi(yaml_path);
    QString img_path = QFileInfo(yi.dir(), image_rel).absoluteFilePath();

    return loadMapFromImage(img_path, res, ox, oy, negate, occ, fre);
}

bool MainWindow::parseYamlKeyDouble(const QString &t, const QString &key, double &out)
{
    QRegularExpression re(QString(R"((^|\n)\s*%1\s*:\s*([-\d.eE+]+))").arg(QRegularExpression::escape(key)));
    auto m = re.match(t);
    if (!m.hasMatch()) return false;
    out = m.captured(2).toDouble();
    return true;
}

bool MainWindow::parseYamlKeyBool(const QString &t, const QString &key, bool &out)
{
    QRegularExpression re(QString(R"((^|\n)\s*%1\s*:\s*(\w+))").arg(QRegularExpression::escape(key)));
    auto m = re.match(t);
    if (!m.hasMatch()) return false;
    const QString v = m.captured(2).trimmed().toLower();
    if (v=="true" || v=="1" || v=="yes") { out=true; return true; }
    if (v=="false"|| v=="0" || v=="no" ) { out=false; return true; }
    return false;
}

bool MainWindow::parseYamlKeyImagePath(const QString &t, QString &out_image_rel)
{
    QRegularExpression re(R"((^|\n)\s*image\s*:\s*("?)([^"\n]+)\2)");
    auto m = re.match(t);
    if (!m.hasMatch()) return false;
    out_image_rel = m.captured(3).trimmed();
    return !out_image_rel.isEmpty();
}

bool MainWindow::parseYamlKeyOrigin(const QString &t, double &ox, double &oy)
{
    QRegularExpression re(R"((^|\n)\s*origin\s*:\s*\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*\]))");
    auto m = re.match(t);
    if (!m.hasMatch()) return false;
    ox = m.captured(2).toDouble();
    oy = m.captured(3).toDouble();
    return true;
}

bool MainWindow::parseYamlKeyThresh(const QString &t, const QString &key, double &out)
{
    return parseYamlKeyDouble(t, key, out);
}

bool MainWindow::askResolutionOrigin(QWidget *parent, double &res, double &ox, double &oy)
{
    bool ok1=false, ok2=false, ok3=false;
    double r = QInputDialog::getDouble(parent, "Resolución",
                                       "Metros por pixel (p.ej. 0.05):",
                                       res, 1e-6, 100.0, 4, &ok1);
    if (!ok1) return false;
    double x = QInputDialog::getDouble(parent, "Origen X",
                                       "Origin.x (m):", ox, -1e6, 1e6, 3, &ok2);
    if (!ok2) return false;
    double y = QInputDialog::getDouble(parent, "Origen Y",
                                       "Origin.y (m):", oy, -1e6, 1e6, 3, &ok3);
    if (!ok3) return false;
    res = r; ox = x; oy = y;
    return true;
}

bool MainWindow::loadMapFromImage(const QString &img_path,
                                  double resolution,
                                  double origin_x, double origin_y,
                                  bool negate,
                                  double occ_thr,
                                  double free_thr)
{
    QImageReader reader(img_path);
    QImage src = reader.read();
    if (src.isNull()) return false;

    QImage gray = src.convertToFormat(QImage::Format_Grayscale8);

    map_w_ = gray.width();
    map_h_ = gray.height();
    map_image_ = QImage(map_w_, map_h_, QImage::Format_Grayscale8);

    for (int y = 0; y < map_h_; ++y) {
        const uchar *src_row = gray.constScanLine(y);
        uchar *dst_row = map_image_.scanLine(map_h_ - 1 - y);
        for (int x = 0; x < map_w_; ++x) {
            const double I = double(src_row[x]) / 255.0; 
            const double p = negate ? I : (1.0 - I);
            uchar c;
            if (p > occ_thr)       c = 0;   
            else if (p < free_thr) c = 255; 
            else                   c = 127; 
            dst_row[x] = c;
        }
    }

    map_res_ = resolution;
    map_origin_x_ = origin_x;
    map_origin_y_ = origin_y;

    map_ready_ = true;
    pois_map_.clear();
    refreshPoiList();
    updateMapView();
    return true;
}
