#include "mainwindow.h"
#include <QApplication>
#include <QCoreApplication>
#include <QSurfaceFormat>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char *argv[])
{
    QCoreApplication::setAttribute(Qt::AA_ShareOpenGLContexts);
    QSurfaceFormat fmt; fmt.setDepthBufferSize(24); fmt.setStencilBufferSize(8);
    QSurfaceFormat::setDefaultFormat(fmt);

    rclcpp::init(argc, argv);
    QApplication app(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("app_ros2v1");

    MainWindow w(node);
    w.show();

    int ret = app.exec();
    rclcpp::shutdown();
    return ret;
}
