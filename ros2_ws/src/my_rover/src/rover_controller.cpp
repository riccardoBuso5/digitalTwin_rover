// Librerie standard C++
#include <algorithm> // Per std::clamp (limitazione dei valori)
#include <chrono>    // Per gestire gli intervalli di tempo (es. 50ms)
#include <cmath>     // Per std::isfinite (verifica validità numeri float)
#include <limits>    // Per limiti numerici (non strettamente usata qui, ma buona pratica)
#include <memory>    // Per i puntatori intelligenti (std::shared_ptr)

// Librerie ROS 2 e messaggi standard
#include "geometry_msgs/msg/twist.hpp"    // Messaggio per comandi di velocità (lineare e angolare)
#include "rclcpp/rclcpp.hpp"              // Libreria core di ROS 2 in C++
#include "sensor_msgs/msg/laser_scan.hpp" // Messaggio per i dati provenienti dai sensori LiDAR/Laser

// Permette di scrivere direttamente "50ms" invece di "std::chrono::milliseconds(50)"
using namespace std::chrono_literals;

/**
 * @class RoverController
 * @brief Nodo ROS 2 che implementa un controller reattivo (stile Braitenberg)
 *        per evitare ostacoli frontali e posteriori tramite due sensori LaserScan.
 */
class RoverController : public rclcpp::Node {
public:
  // Costruttore del nodo: inizializza il nome del nodo e le variabili di stato
  RoverController()
      : Node("rover_controller"),
        front_dist_(2.0), // Distanza iniziale fittizia frontale (campo libero)
        rear_dist_(2.0),  // Distanza iniziale fittizia posteriore (campo libero)
        smooth_lin_(0.0), // Velocità lineare filtrata iniziale
        smooth_ang_(0.0)  // Velocità angolare filtrata iniziale
  {
    // Publisher sul topic "/cmd_vel" per inviare comandi di moto ai motori (coda di 18 messaggi)
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 18);

    // Subscriber per il sensore anteriore.
    // Usa SensorDataQoS() (Best Effort) ideale per flussi ad alta frequenza come i LiDAR.
    front_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/front_sensor/scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
          // Callback lambda: estrae la distanza minima rilevata frontalmente
          front_dist_ = get_min_range(msg);
        });

    // Subscriber per il sensore posteriore
    rear_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/rear_sensor/scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
          // Callback lambda: estrae la distanza minima rilevata posteriormente
          rear_dist_ = get_min_range(msg);
        });

    // Timer periodico: esegue la funzione control_loop ogni 50 millisecondi (frequenza: 20 Hz)
    timer_ = this->create_wall_timer(
        50ms, std::bind(&RoverController::control_loop, this));

    // Stampa un messaggio di avvio nella console di ROS 2
    RCLCPP_INFO(this->get_logger(), "Controller Braitenberg attivo!");
  }

private:
  /**
   * @brief Trova la distanza minima valida all'interno di una scansione LaserScan.
   * @param msg Puntatore al messaggio LaserScan ricevuto.
   * @return La distanza minima valida in metri (o range_max se nessun ostacolo è rilevato).
   */
  double get_min_range(const sensor_msgs::msg::LaserScan::SharedPtr &msg) {
    double min_val = msg->range_max; // Parte dalla portata massima del sensore
    for (float r : msg->ranges) {
      // Filtra valori non validi (NaN o Inf) e letture al di sotto della portata minima
      if (std::isfinite(r) && r >= msg->range_min && r < min_val) {
        min_val = r;
      }
    }
    return min_val;
  }

  /**
   * @brief Converte una distanza fisica in uno stimolo normalizzato [0.0, 1.0].
   *        0.0 = nessun pericolo (ostacolo oltre la soglia).
   *        1.0 = pericolo massimo (ostacolo a distanza zero).
   */
  double compute_stimulus(double distance, double threshold) {
    if (distance >= threshold) {
      return 0.0;
    }
    // Calcolo lineare inverso limitato tra 0.0 e 1.0
    return std::clamp(1.0 - (distance / threshold), 0.0, 1.0);
  }

  /**
   * @brief Costruisce e pubblica il messaggio Twist su /cmd_vel.
   */
  void set_velocity(double linear_x, double angular_z) {
    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x = linear_x;   // Velocità avanti/indietro (m/s)
    msg.angular.z = angular_z; // Velocità di rotazione attorno all'asse verticale (rad/s)
    cmd_pub_->publish(msg);
  }

  /**
   * @brief Ciclo principale di controllo (eseguito a 20 Hz).
   *        Calcola gli stimoli, determina le velocità target e applica uno smoothing.
   */
  void control_loop() {
    // --- Parametri di taratura (Tuning) ---
    const double v_base = 0.35;    // Velocità di crociera in campo libero (m/s)
    const double threshold = 0.80; // Distanza sotto la quale il sensore reagisce (m)
    const double k_front = 0.75;   // Peso della frenata/retromarcia per ostacolo anteriore
    const double k_rear = 0.60;    // Peso dell'accelerazione per ostacolo posteriore
    const double k_turn = 1.40;    // Intensità della sterzata per evitare l'ostacolo
    const double alpha = 0.25;     // Coefficiente filtro EMA (0 = immobile, 1 = nessuna inerzia)

    // 1. Calcolo degli stimoli dai due sensori
    double s_front = compute_stimulus(front_dist_, threshold);
    double s_rear  = compute_stimulus(rear_dist_, threshold);

    // 2. Legge di controllo (Veicolo di Braitenberg)
    // - Se s_front cresce, il rover rallenta e (se k_front > v_base) va in retromarcia.
    // - Se s_rear cresce, il rover accelera in avanti per allontanarsi.
    double target_lin = v_base - (k_front * s_front) + (k_rear * s_rear);

    // - Qualsiasi stimolo (anteriore o posteriore) induce una rotazione (sempre in senso antiorario/positivo)
    double target_ang = k_turn * (s_front + s_rear);

    // 3. Saturazione (Clamping) per motivi di sicurezza meccanica/cinematica
    target_lin = std::clamp(target_lin, -0.5, 0.5);
    target_ang = std::clamp(target_ang, -1.5, 1.5);

    // 4. Filtro passa-basso esponenziale (EMA - Exponential Moving Average)
    // Evita strattoni ai motori smorzando le variazioni brusche tra un ciclo e l'altro
    smooth_lin_ = alpha * target_lin + (1.0 - alpha) * smooth_lin_;
    smooth_ang_ = alpha * target_ang + (1.0 - alpha) * smooth_ang_;

    // 5. Invio del comando filtrato
    set_velocity(smooth_lin_, smooth_ang_);
  }

  // Puntatori agli oggetti ROS 2 (Publisher, Subscriber, Timer)
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr front_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr rear_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Variabili di stato interne
  double front_dist_; // Ultima distanza minima anteriore (m)
  double rear_dist_;  // Ultima distanza minima posteriore (m)
  double smooth_lin_; // Velocità lineare attuale post-filtro
  double smooth_ang_; // Velocità angolare attuale post-filtro
};

// --- Punto di ingresso del programma ---
int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);                          // Inizializza il middleware ROS 2
  rclcpp::spin(std::make_shared<RoverController>()); // Mantiene attivo il nodo in ascolto di timer e topic
  rclcpp::shutdown();                                // Pulisce le risorse alla chiusura (es. Ctrl+C)
  return 0;
}
