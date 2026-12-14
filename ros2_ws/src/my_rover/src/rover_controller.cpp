#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

/**
 * @class RoverController
 * @brief Nodo ROS 2 reattivo con 3 sensori ad ultrasuoni e stabilizzazione IMU.
 */
class RoverController : public rclcpp::Node {
public:
  RoverController():
        Node("rover_controller"),
        us_front_dist_(4.0), //distanza iniziale sensore centrale
        us_left_dist_(4.0), //distanza sensore sx
        us_right_dist_(4.0),  //distanza sensore dx
        imu_yaw_rate_(0.0), //velocita angolare iniziale attorno a Z
        imu_roll_(0.0),   //angolo di rollio iniziale (rad)
        imu_pitch_(0.0),  //angolo di beccheggio iniziale
        imu_received_(false), //flag per vedere se abbiamo già ricevuto almeno un dato imu
        smooth_lin_(0.0), //velocità iniziale filtrata
        smooth_ang_(0.0) //velocità angolare filtrata iniziale
      {
      //pubblico sul topic
      cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 18);

    // 1. Ultrasuoni Anteriore Centrale
    us_front_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/us_front/scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
          us_front_dist_ = get_min_range(msg);
        });

    // 2. Ultrasuoni Anteriore Sinistro
    us_left_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/us_left/scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
          us_left_dist_ = get_min_range(msg);
        });

    // 3. Ultrasuoni Anteriore Destro
    us_right_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/us_right/scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
          us_right_dist_ = get_min_range(msg);
        });

    // 4. Sensore IMU (giroscopio + orientamento)
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/imu", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          imu_callback(msg);
        });

    // Ciclo di controllo a 20 Hz (ogni 50 ms)
    timer_ = this->create_wall_timer(
        50ms, std::bind(&RoverController::control_loop, this));

    //stampa di controllo nel terminale    
    RCLCPP_INFO(this->get_logger(), "Controller 3 Ultrasuoni + IMU attivo!");
  }

private:
  /**
   * @brief Estrae la distanza minima valida all'interno del cono acustico simulato.
   * @param msg Puntatore al messaggio LaserScan ricevuto dal sensore.
   * @return Distanza minima in metri (oppure range_max se non ci sono ostacoli).
   */
  double get_min_range(const sensor_msgs::msg::LaserScan::SharedPtr &msg) {
    double min_val = msg->range_max;
    for (float r : msg->ranges) {
      //scarto i valori non validis
      if (std::isfinite(r) && r >= msg->range_min && r < min_val) {
        min_val = r;
      }
    }
    return min_val;
  }

  /**
   * @brief Elabora i dati dell'IMU: estrae la velocità di rotazione (Yaw Rate)
   *        e converte il quaternione di orientamento in angoli di Eulero (Roll e Pitch).
   */ 
  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr &msg) {
    imu_received_ = true; //segno che il sensore è attivo e sta trasmettendo

    // Velocità angolare attorno all'asse Z (rad/s) dal giroscopio
    if (std::isfinite(msg->angular_velocity.z)) {
      imu_yaw_rate_ = msg->angular_velocity.z;
    }

    //estraggo le 4 componenti per l'orientamento
    double qx = msg->orientation.x;
    double qy = msg->orientation.y;
    double qz = msg->orientation.z;
    double qw = msg->orientation.w;

    //normalizza 
    double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (norm > 1e-6) {
      qx /= norm;
      qy /= norm;
      qz /= norm;
      qw /= norm;

      // Roll (inclinazione laterale - asse X)
      double sinr_cosp = 2.0 * (qw * qx + qy * qz);
      double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
      imu_roll_ = std::atan2(sinr_cosp, cosr_cosp);

      // Pitch (beccheggio avanti/indietro - asse Y)
      double sinp = 2.0 * (qw * qy - qz * qx);
      if (std::abs(sinp) >= 1.0) {
        //gestione ribaltamento 
        imu_pitch_ = std::copysign(M_PI / 2.0, sinp);
      } else {
        imu_pitch_ = std::asin(sinp);
      }
    }
  }

  /**
   * @brief Converte una distanza in metri in uno stimolo normalizzato [0.0, 1.0].
   *        0.0 = ostacolo lontano (oltre la soglia).
   *        1.0 = ostacolo a distanza zero.
   */
  double compute_stimulus(double distance, double threshold) {
    if (distance >= threshold) {
      return 0.0;
    }
    return std::clamp(1.0 - (distance / threshold), 0.0, 1.0);
  }

  /**
   * @brief Impacchetta e pubblica il comando di velocità Twist sul topic /cmd_vel.
   */
  void set_velocity(double linear_x, double angular_z) {
    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x = linear_x;
    msg.angular.z = angular_z;
    cmd_pub_->publish(msg);
  }


  /**
   * @brief Ciclo principale di controllo (eseguito 20 volte al secondo).
   */
  void control_loop() {
    // --- Parametri di taratura ---
    const double v_base = 0.35;         // Velocità di crociera (m/s)
    const double thresh_front = 0.90;   // Soglia sensore frontale (m)
    const double thresh_side = 0.75;    // Soglia sensori laterali (m)
    const double k_front = 0.75;        // Frenata/retromarcia frontale
    const double k_side_brake = 0.20;   // Rallentamento in curva
    const double k_turn = 1.60;         // Guadagno sterzata
    const double k_imu_damp = 0.25;     // Smorzamento giroscopico (stabilizza la rotazione)
    const double max_tilt_rad = 0.45;   // Limite sicurezza inclinazione (~25 gradi)
    const double alpha = 0.25;          // Filtro passa-basso EMA

    // 1. Sicurezza antiribaltamento tramite IMU (Roll / Pitch)
    //se sale su un ostacolo o si inclina, blocco i motori
    if (imu_received_ && (std::abs(imu_roll_) > max_tilt_rad || std::abs(imu_pitch_) > max_tilt_rad)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "Inclinazione eccessiva rilevata dall'IMU! Arresto di sicurezza.");
      smooth_lin_ = 0.0;
      smooth_ang_ = 0.0;
      set_velocity(0.0, 0.0);
      return;
    }

    // 2. Calcolo stimoli ultrasuoni
    double s_front = compute_stimulus(us_front_dist_, thresh_front);
    double s_left  = compute_stimulus(us_left_dist_, thresh_side);
    double s_right = compute_stimulus(us_right_dist_, thresh_side);

    // 3. Velocità lineare target
    double target_lin = v_base - (k_front * s_front) - (k_side_brake * std::max(s_left, s_right));

    // 4. Velocità angolare target + smorzamento giroscopico IMU
    double side_turn = k_turn * (s_right - s_left);
    double escape_dir = (us_left_dist_ >= us_right_dist_) ? 1.0 : -1.0;
    double front_turn = (k_turn * 0.8) * s_front * escape_dir;

    // Sottrae una quota proporzionale alla velocità angolare reale (imu_yaw_rate_)
    // per evitare sbandate e mantenere il rover dritto quando non ci sono ostacoli
    double target_ang = (side_turn + front_turn) - (k_imu_damp * imu_yaw_rate_);

    // 5. Saturazione e filtro passa-basso
    target_lin = std::clamp(target_lin, -0.45, 0.50);
    target_ang = std::clamp(target_ang, -1.50, 1.50);

    smooth_lin_ = alpha * target_lin + (1.0 - alpha) * smooth_lin_;
    smooth_ang_ = alpha * target_ang + (1.0 - alpha) * smooth_ang_;

    //pubblico i dati 
    set_velocity(smooth_lin_, smooth_ang_);
  }

  //oggetti di ros2
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr us_front_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr us_left_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr us_right_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  //ultimi valori misurati

  //sensori
  double us_front_dist_;
  double us_left_dist_;
  double us_right_dist_;

  //imu
  double imu_yaw_rate_;
  double imu_roll_;
  double imu_pitch_;
  bool imu_received_;

  //filtri
  double smooth_lin_;
  double smooth_ang_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv); //inizializzo ROS2
  rclcpp::spin(std::make_shared<RoverController>());//avvio il loop degli eventi
  rclcpp::shutdown();//rilascio le risorse quando viene chiuso il ciclo
  return 0;
}
