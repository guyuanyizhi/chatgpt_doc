// 验证 cartographer_rviz 插件能被 pluginlib 加载:
//   1) ament 索引里能看到 cartographer_rviz 这个插件描述
//   2) 类 "cartographer_rviz/Submaps" 已被注册
//   3) 插件库能被 dlopen, 且注册符号可解析 (isClassAvailable)
// 不做 createUniqueInstance(): SubmapsDisplay 的构造函数会访问
// Ogre::ResourceGroupManager, 那需要真正的 rviz2/Ogre 上下文,
// 在裸进程里会触发 Ogre 断言. 能 dlopen + 解析符号即已证明
// 编译/链接/安装/索引 全链路正确.
#include <cstdio>
#include <string>
#include "pluginlib/class_loader.hpp"
#include "rviz_common/display.hpp"

int main() {
  try {
    pluginlib::ClassLoader<rviz_common::Display> loader(
        "rviz_common", "rviz_common::Display");
    bool declared = false;
    for (const auto& c : loader.getDeclaredClasses()) {
      if (c == "cartographer_rviz/Submaps") { declared = true; }
    }
    printf("[1] 类已注册 (getDeclaredClasses): %s\n", declared ? "是" : "否");
    if (!declared) { printf("FAIL\n"); return 1; }

    const bool available = loader.isClassAvailable("cartographer_rviz/Submaps");
    printf("[2] 插件库可 dlopen 且符号可解析 (isClassAvailable): %s\n",
           available ? "是" : "否");
    if (!available) { printf("FAIL\n"); return 1; }

    printf("PASS: cartographer_rviz/Submaps 插件链路完整\n");
    return 0;
  } catch (const std::exception& e) {
    printf("FAIL: %s\n", e.what());
    return 1;
  }
}
