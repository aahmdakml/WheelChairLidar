#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>

#include <chrono>
#include <iostream>
#include <thread>

int main()
{
  gz::transport::Node node;
  auto publisher = node.Advertise<gz::msgs::Twist>("/wheelchair/cmd_vel");
  if (!publisher)
  {
    std::cerr << "Tidak dapat membuka publisher /wheelchair/cmd_vel\n";
    return 1;
  }

  for (int i = 0; i < 50 && !publisher.HasConnections(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (!publisher.HasConnections())
  {
    std::cerr << "DiffDrive belum menerima /wheelchair/cmd_vel\n";
    return 1;
  }
  std::cout << "READY" << std::endl;

  double linear = 0.0;
  double angular = 0.0;
  while (std::cin >> linear >> angular)
  {
    gz::msgs::Twist command;
    command.mutable_linear()->set_x(linear);
    command.mutable_angular()->set_z(angular);
    if (!publisher.Publish(command))
    {
      std::cerr << "Gagal mengirim cmd_vel\n";
      return 1;
    }
  }
  gz::msgs::Twist stop;
  publisher.Publish(stop);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  return 0;
}
