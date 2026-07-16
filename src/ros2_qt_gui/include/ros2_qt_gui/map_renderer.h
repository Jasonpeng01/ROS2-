#ifndef MAP_RENDERER_H
#define MAP_RENDERER_H

#include <QObject>
#include <QImage>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QPointF>
#include <QPen>
#include <QBrush>
#include <vector>

/**
 * 栅格地图渲染器
 * 将 ROS OccupancyGrid 转换为 QGraphicsScene 显示
 */
class MapRenderer : public QObject
{
    Q_OBJECT

public:
    explicit MapRenderer(QGraphicsScene* scene, QObject* parent = nullptr);

    void updateMap(const QImage& map, double originX, double originY, double resolution,
                   double width, double height);
    void updateRobotPose(double x, double y, double theta);
    void updatePlan(const QVector<QPointF>& points);
    void clearPlan();
    void clear();

    // 坐标转换
    QPointF worldToPixel(double wx, double wy) const;
    QPointF pixelToWorld(double px, double py) const;
    bool hasMap() const { return has_map_; }

private:
    QGraphicsScene* scene_;
    bool has_map_ = false;

    // 地图参数
    double origin_x_ = 0.0;
    double origin_y_ = 0.0;
    double resolution_ = 0.05;
    double map_width_ = 0.0;
    double map_height_ = 0.0;

    // 显示元素
    QGraphicsPixmapItem* map_item_ = nullptr;
    QGraphicsEllipseItem* robot_item_ = nullptr;
    QGraphicsLineItem* robot_dir_item_ = nullptr;
    QGraphicsPathItem* plan_item_ = nullptr;
    QGraphicsEllipseItem* goal_item_ = nullptr;

    // 缓存路线数据（地图刷新后重绘）
    QVector<QPointF> cached_plan_points_;

    // 内部方法
    void redrawPlan();

    // 绘制样式
    QPen robot_pen_{Qt::green, 2};
    QBrush robot_brush_{Qt::green};
    QPen plan_pen_{QColor("#00ffcc"), 3};
};

#endif // MAP_RENDERER_H
