#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <chrono>
#include <iomanip>
#include <fstream>
#include <sstream>

class Nav2Benchmark {
public:
  Nav2Benchmark()
    : Node("nav2_benchmark") {
    
    this->declare_parameter<std::string>("planner_types", "smac_hybrid,theta_star,adaptive_dwa_cpu,adaptive_dwa_gpu");
    this->declare_parameter<int>("num_runs", 10);
    this->declare_parameter<int>("run_duration", 30);
    this->declare_parameter<std::string>("output_dir", "./results");
    
    auto planner_types_str = this->get_parameter("planner_types").as_string();
    num_runs_ = this->get_parameter("num_runs").as_int();
    run_duration_ = this->get_parameter("run_duration").as_int();
    output_dir_ = this->get_parameter("output_dir").as_string();
    
    std::istringstream iss(planner_types_str);
    std::string planner;
    while (std::getline(iss, planner, ',')) {
      planner_types_.push_back(planner);
      while (!planner.empty() && std::isspace(planner.back())) planner.pop_back();
    }
    
    RCLCPP_INFO(this->get_logger(), "Nav2 Benchmark Tool");
    RCLCPP_INFO(this->get_logger(), "  Planners: %zu", planner_types_.size());
    RCLCPP_INFO(this->get_logger(), "  Runs per planner: %d", num_runs_);
    RCLCPP_INFO(this->get_logger(), "  Run duration: %d s", run_duration_);
    RCLCPP_INFO(this->get_logger(), "  Output dir: %s", output_dir_.c_str());
  }
  
  void run() {
    for (const auto& planner : planner_types_) {
      RCLCPP_INFO(this->get_logger(), "Benchmarking planner: %s", planner.c_str());
      
      for (int run = 0; run < num_runs_; ++run) {
        RCLCPP_INFO(this->get_logger(), "Run %d/%d for %s", run + 1, num_runs_, planner.c_str());
        
        auto start = std::chrono::high_resolution_clock::now();
        
        bool success = executeRun(planner);
        
        auto end = std::chrono::high_resolution_clock::now();
        double duration = std::chrono::duration<double>(end - start).count();
        
        RCLCPP_INFO(this->get_logger(), "Run completed: success=%s, duration=%.2f s", 
                    success ? "true" : "false", duration);
        
        std::this_thread::sleep_for(std::chrono::seconds(2));
      }
    }
    
    generateReport();
  }

private:
  bool executeRun(const std::string& planner) {
    std::string launch_cmd = "ros2 launch adaptive_dwa_planner dynabarn_eval.launch.py planner_type:=" + planner;
    
    int result = std::system(launch_cmd.c_str());
    
    return (result == 0);
  }
  
  void generateReport() {
    std::string report_path = output_dir_ + "/benchmark_report.txt";
    std::ofstream report(report_path);
    
    if (!report.is_open()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to create report file: %s", report_path.c_str());
      return;
    }
    
    report << "=== Nav2 Benchmark Report ===\n";
    report << "Generated: " << std::chrono::system_clock::now() << "\n\n";
    
    report << "Tested Planners:\n";
    for (const auto& planner : planner_types_) {
      report << "  - " << planner << "\n";
    }
    
    report << "\nConfiguration:\n";
    report << "  Runs per planner: " << num_runs_ << "\n";
    report << "  Run duration: " << run_duration_ << " s\n";
    
    report << "\nMetrics:\n";
    report << "  - Success rate\n";
    report << "  - Collision rate\n";
    report << "  - Mean planning time\n";
    report << "  - Mean control latency\n";
    report << "  - Path efficiency\n";
    
    report.close();
    
    RCLCPP_INFO(this->get_logger(), "Report generated: %s", report_path.c_str());
  }

  std::vector<std::string> planner_types_;
  int num_runs_;
  int run_duration_;
  std::string output_dir_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  
  auto benchmark = std::make_shared<Nav2Benchmark>();
  
  benchmark->run();
  
  rclcpp::shutdown();
  return 0;
}
