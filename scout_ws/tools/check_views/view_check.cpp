#include <QApplication>
#include <QTimer>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/visualization_frame.hpp>
#include <rviz_common/visualization_manager.hpp>
int main(int argc,char **argv) {
  if (argc != 2) return 2;
  rclcpp::init(argc,argv);
  QApplication app(argc,argv);
  int result=1;
  {
    auto node=std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>("scout_view_check");
    rviz_common::VisualizationFrame frame(node);
    frame.setApp(&app);
    frame.setSplashPath("");
    frame.initialize(node, QString(argv[1]));
    auto manager=frame.getManager()->getViewManager();
    auto check=[&](const char *label, const char *target,int scale) {
      auto controller=manager->getCurrent();
      auto t=controller->subProp("Target Frame")->getValue().toString();
      auto s=controller->subProp("Scale")->getValue().toFloat();
      std::cout << label << " target=" << t.toStdString() << " scale=" << s << std::endl;
      return t==target && std::abs(s-scale) < .001f;
    };
    QTimer::singleShot(700,[&]() {
      std::cout << "saved=" << manager->getNumViews() << std::endl;
      bool ok=manager->getNumViews()==2 && check("default","base_footprint",65);
      if (ok) {
        for (int i:{1,0}) {
          auto saved=manager->getViewAt(i);
          auto label=saved->getName().toStdString();
          manager->setCurrentFrom(saved);
          ok=check(label.c_str(),i?"map":"base_footprint",i?20:65)&&ok;
        }
      }
      result=ok?0:3;
      app.quit();
    });
    app.exec();
  }
  rclcpp::shutdown();
  return result;
}
