#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QTimer>
#include <QLabel>
#include <QShortcut>
#include <QElapsedTimer>
#include <QImage>
#include <QTabWidget>
#include <QPointF>
#include <QListWidget>
#include <QPushButton>
#include <QDir>
#include <vector>
#include <memory>
#include <limits>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <image_transport/image_transport.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(rclcpp::Node::SharedPtr node, QWidget *parent = nullptr);
    ~MainWindow();

private slots:
    //ROS2
    void onSpinOnce();
    void onPublishTick();

    //Teleop
    void onForward();
    void onBackward();
    void onTurnLeft();
    void onTurnRight();
    void onStop();
    
    //Patrullaje
    void onPatrolStart();
    void onPatrolStop();

    //Para abrir el mapa
    void onOpenMapFile();

    //Puntos en mapa
    void onPoiRemove();
    void onPoiClear();

private:
    struct Poi {
        QPointF pos;   // posición en "map" (metros)
        double  yaw;   // orientación en radianes
    };

    static double yawFromQuat(double x, double y, double z, double w);

    inline void startPublishingIfNeeded() {
        if (!publish_timer_.isActive()) publish_timer_.start();
    }
    inline double clamp(double v, double lo, double hi) {
        return std::max(lo, std::min(v, hi));
    }

    QString pois_file_path_ = QDir::homePath() + "/.turtlebot3_pois.txt";

    void savePoisToFile() const;
    void loadPoisFromFile();

    //Camara(video)
    void onImage(const sensor_msgs::msg::Image::ConstSharedPtr &msg);
    void resizeEvent(QResizeEvent *ev) override;

    //Para ver el mapa y marcar/quitar puntos
    void onMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
    bool eventFilter(QObject *watched, QEvent *event) override; 
    void updateMapView();                                       
    QPointF labelPxToMapXY(const QPoint &label_px) const;       
    QPoint  mapXYToLabelPx(const QPointF &map_xy) const;        
    void addPoi(const QPointF &map_xy, double yaw_rad);
    void refreshPoiList();
    
    void drawArrow(QPainter &painter, const QPoint &center_px, double yaw_map) const;
    
    // --- Estado para colocar una flecha tipo RViz (click, arrastrar, click) ---
    bool   placing_poi_{false};          // ¿estamos en medio de "dibujar" una flecha?
    QPointF temp_poi_map_pos_;           // posición (x,y) del punto en el mapa
    double temp_poi_yaw_{0.0};           // orientación provisional en radianes
    
    // --- Patrulla con Nav2 (NavigateToPose) ---
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNav  = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    GoalHandleNav::SharedPtr current_goal_;

    bool patrol_active_{false};
    std::size_t patrol_index_{0};
    std::vector<Poi> patrol_points_;   // copia de pois_map_ al iniciar la patrulla

    QPushButton *btn_patrol_start_{nullptr};
    QPushButton *btn_patrol_stop_{nullptr};

    void sendPatrolGoal(std::size_t index);
    
    // --- Serialización automática del mapa (slam_toolbox) ---
    // Debe coincidir con slam_toolbox.map_file_name en tu YAML de slam
    std::string serialized_map_path_ = "/home/felipe/mapas/sesion";

    void serializeMapAsync();
    
    //Para subir el mapa
    bool loadMapFromYaml(const QString &yaml_path);
    bool loadMapFromImage(const QString &img_path,
                          double resolution,
                          double origin_x, double origin_y,
                          bool negate,
                          double occ_thr = 0.65,
                          double free_thr = 0.196);

    static bool parseYamlKeyDouble(const QString &text, const QString &key, double &out);
    static bool parseYamlKeyBool  (const QString &text, const QString &key, bool &out);
    static bool parseYamlKeyImagePath(const QString &text, QString &out_image_rel);
    static bool parseYamlKeyOrigin(const QString &text, double &ox, double &oy);
    static bool parseYamlKeyThresh(const QString &text, const QString &key, double &out);
    static bool askResolutionOrigin(QWidget *parent, double &res, double &ox, double &oy);

    std::unique_ptr<Ui::MainWindow> ui;

    //ROS2
    rclcpp::Node::SharedPtr node_;
    // TF para obtener la pose en el frame "map"
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    
    //publicador de velocidad
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
    //Odometria
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;

    //Estados del robot
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr sub_batt_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr    sub_scan_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr          sub_imu_;

    // Camara
    image_transport::Subscriber image_sub_;
    QLabel *video_label_{nullptr};
    QImage  last_frame_;
    QElapsedTimer fps_timer_;
    QLabel *fps_label_{nullptr};
    
    // Throttling de actualización de video (para no saturar CPU)
    QElapsedTimer last_video_update_;
    int video_update_period_ms_{80};   // ~12.5 FPS (sube este valor si quieres menos FPS)

    //argumentos de la camara
    std::string camera_base_topic_ = "/image_raw";
    std::string camera_transport_  = "compressed";

    // Mapa
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
    QLabel *map_label_{nullptr};
    QImage  map_image_;
    bool    map_ready_{false};

    //datos del .yaml
    double  map_res_{0.05};
    int     map_w_{0}, map_h_{0};
    double  map_origin_x_{0.0}, map_origin_y_{0.0};
    
    // Zoom del mapa 
    double map_zoom_{0.8};

    std::vector<Poi> pois_map_;
    
    // --- Pose del robot para dibujarla en el mapa ---
    bool   robot_pose_valid_{false};
    double robot_x_{0.0};
    double robot_y_{0.0};
    double robot_yaw_{0.0};

    //temporizadores
    QTimer spin_timer_;
    QTimer publish_timer_;

    //para supervisar la salud del robot
    QElapsedTimer last_batt_;
    QElapsedTimer last_lidar_;
    QElapsedTimer last_imu_;

    //UI
    QTabWidget *tabs_{nullptr};
    QLabel *pose_label_{nullptr};
    QLabel *vel_cmd_label_{nullptr};
    QLabel *vel_odom_label_{nullptr};
    QLabel *help_label_{nullptr};

    //Panel de salud
    QLabel *batt_label_{nullptr};
    QLabel *lidar_label_{nullptr};
    QLabel *imu_label_{nullptr};

    // Panel de Puntos
    QListWidget *poi_list_{nullptr};
    QPushButton *btn_poi_remove_{nullptr};
    QPushButton *btn_poi_clear_{nullptr};

    //info de movimiento
    double lin_cmd_{0.0};
    double ang_cmd_{0.0};

    // Parametros de movimiento
    const double step_lin_{0.05};
    const double step_ang_{0.05};
    const double lin_max_{1.5};
    const double ang_max_{3.0};
};

#endif // MAINWINDOW_H
