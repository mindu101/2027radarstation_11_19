// 来源：复用 radar_docker/container/rviz 的 Qt 原生窗口修复。
#include <QApplication>
#include <rviz/visualizer_app.h>

int main(int argc, char **argv) {
  // 复用 radar_docker/container/rviz 的 X11 修复：OGRE 需要原生窗口，
  // 但不能连带把旁边的 Qt 面板都变为原生窗口，否则可能出现黑屏/重绘残影。
  QApplication::setAttribute(Qt::AA_DontCreateNativeWidgetSiblings);
  QApplication::setAttribute(Qt::AA_DisableHighDpiScaling);
  QApplication app(argc, argv);
  rviz::VisualizerApp visualizer;
  return visualizer.init(argc, argv) ? app.exec() : 1;
}
