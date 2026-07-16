#include "ros2_qt_gui/map_renderer.h"
#include <QPen>
#include <QBrush>
#include <QPainterPath>
#include <QGraphicsTextItem>
#include <QGraphicsEllipseItem>
#include <QGraphicsLineItem>
#include <QGraphicsPathItem>
#include <QGraphicsPixmapItem>
#include <cmath>
#include <QDebug>

MapRenderer::MapRenderer(QGraphicsScene* scene, QObject* parent)
    : QObject(parent), scene_(scene)
{
    // 初始占位
    scene_->addText("等待 /map 数据...",
                    QFont("Arial", 16))->setDefaultTextColor(Qt::gray);
}

void MapRenderer::updateMap(const QImage& map, double originX, double originY,
                            double resolution, double width, double height)
{
    // 清除旧元素
    scene_->clear();
    map_item_ = nullptr;
    robot_item_ = nullptr;
    robot_dir_item_ = nullptr;
    plan_item_ = nullptr;

    // 保存参数
    origin_x_ = originX;
    origin_y_ = originY;
    resolution_ = resolution;
    map_width_ = width;
    map_height_ = height;
    has_map_ = true;

    // 将地图加入场景
    QPixmap pixmap = QPixmap::fromImage(map);
    map_item_ = scene_->addPixmap(pixmap);

    // 设置场景范围 (以地图坐标为准，左上角是原点)
    scene_->setSceneRect(0, 0, map.width(), map.height());

    qDebug() << "Map updated:" << map.width() << "x" << map.height()
             << "origin:" << originX << originY << "res:" << resolution;

    // 重新渲染缓存的路线
    if (!cached_plan_points_.isEmpty()) {
        redrawPlan();
    }
}

void MapRenderer::updateRobotPose(double x, double y, double theta)
{
    if (!has_map_ || !scene_) return;

    QPointF pixel = worldToPixel(x, y);
    double robotSize = 8.0;

    // 更新或创建机器人点
    if (!robot_item_) {
        robot_item_ = scene_->addEllipse(
            pixel.x() - robotSize/2, pixel.y() - robotSize/2,
            robotSize, robotSize, robot_pen_, robot_brush_);
        robot_item_->setZValue(10);
    } else {
        robot_item_->setRect(pixel.x() - robotSize/2, pixel.y() - robotSize/2,
                             robotSize, robotSize);
    }

    // 方向指示线
    double lineLen = 20.0;
    QPointF endPoint(pixel.x() + lineLen * cos(theta),
                     pixel.y() - lineLen * sin(theta)); // Y轴翻转
    if (!robot_dir_item_) {
        robot_dir_item_ = scene_->addLine(
            pixel.x(), pixel.y(), endPoint.x(), endPoint.y(),
            QPen(Qt::red, 2));
        robot_dir_item_->setZValue(11);
    } else {
        QLineF line(pixel, endPoint);
        auto* lineItem = dynamic_cast<QGraphicsLineItem*>(robot_dir_item_);
        if (lineItem) lineItem->setLine(line);
    }
}

void MapRenderer::updatePlan(const QVector<QPointF>& points)
{
    if (points.isEmpty()) return;

    // 缓存路线数据
    cached_plan_points_ = points;

    if (!has_map_) return;

    redrawPlan();
}

void MapRenderer::redrawPlan()
{
    if (cached_plan_points_.isEmpty() || !has_map_) return;

    QPainterPath path;
    QPointF start = worldToPixel(cached_plan_points_[0].x(), cached_plan_points_[0].y());
    path.moveTo(start);

    for (int i = 1; i < cached_plan_points_.size(); ++i) {
        QPointF p = worldToPixel(cached_plan_points_[i].x(), cached_plan_points_[i].y());
        path.lineTo(p);
    }

    // 目标点标记
    if (!cached_plan_points_.isEmpty()) {
        QPointF last = worldToPixel(cached_plan_points_.last().x(), cached_plan_points_.last().y());
        if (!goal_item_) {
            goal_item_ = scene_->addEllipse(last.x() - 4, last.y() - 4, 8, 8,
                                            QPen(QColor("#ff4444"), 2), QBrush(QColor("#ff4444")));
            goal_item_->setZValue(6);
        } else {
            goal_item_->setRect(last.x() - 4, last.y() - 4, 8, 8);
        }
    }

    if (!plan_item_) {
        plan_item_ = scene_->addPath(path, plan_pen_);
        plan_item_->setZValue(5);
    } else {
        plan_item_->setPath(path);
    }
}

void MapRenderer::clearPlan()
{
    cached_plan_points_.clear();
    if (plan_item_) {
        scene_->removeItem(plan_item_);
        delete plan_item_;
        plan_item_ = nullptr;
    }
    if (goal_item_) {
        scene_->removeItem(goal_item_);
        delete goal_item_;
        goal_item_ = nullptr;
    }
}

void MapRenderer::clear()
{
    scene_->clear();
    map_item_ = nullptr;
    robot_item_ = nullptr;
    robot_dir_item_ = nullptr;
    plan_item_ = nullptr;
    goal_item_ = nullptr;
    cached_plan_points_.clear();
    has_map_ = false;
    scene_->addText("等待 /map 数据...",
                    QFont("Arial", 16))->setDefaultTextColor(Qt::gray);
}

QPointF MapRenderer::worldToPixel(double wx, double wy) const
{
    // 世界坐标 -> 像素坐标 (Y轴翻转)
    double px = (wx - origin_x_) / resolution_;
    double py = (origin_y_ + map_height_ - wy) / resolution_;
    return QPointF(px, py);
}

QPointF MapRenderer::pixelToWorld(double px, double py) const
{
    // 像素坐标 -> 世界坐标
    double wx = origin_x_ + px * resolution_;
    double wy = origin_y_ + map_height_ - py * resolution_;
    return QPointF(wx, wy);
}
