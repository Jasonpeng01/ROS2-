#include <QApplication>
#include <QFile>
#include <QDebug>
#include <rclcpp/rclcpp.hpp>
#include "ros2_qt_gui/mainwindow.h"

int main(int argc, char* argv[])
{
    // 1. 初始化 ROS2
    rclcpp::init(argc, argv);

    // 2. 初始化 Qt
    QApplication app(argc, argv);
    app.setApplicationName("ROS2 Robot Simulation Console");
    app.setApplicationVersion("1.0.0");

    // 3. 加载样式表
    QFile styleFile(":/style.qss");
    if (styleFile.open(QFile::ReadOnly | QFile::Text)) {
        QString style = QString::fromUtf8(styleFile.readAll());
        app.setStyleSheet(style);
        styleFile.close();
        qDebug() << "Style loaded from resources";
    } else {
        qWarning() << "Failed to load style.qss, using default dark theme";
        // 默认暗色调色板
        QPalette darkPalette;
        darkPalette.setColor(QPalette::Window, QColor(15, 12, 41));
        darkPalette.setColor(QPalette::WindowText, QColor(221, 238, 255));
        darkPalette.setColor(QPalette::Base, QColor(26, 26, 58));
        darkPalette.setColor(QPalette::Text, QColor(221, 238, 255));
        app.setPalette(darkPalette);
    }

    // 4. 创建并显示主窗口
    MainWindow mainWindow;
    mainWindow.show();

    // 5. Qt 事件循环（ROS2 在独立线程中运行）
    int result = app.exec();

    // 6. 清理
    rclcpp::shutdown();

    return result;
}
