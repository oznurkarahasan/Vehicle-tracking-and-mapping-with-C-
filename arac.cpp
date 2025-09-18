#include <iostream>
#include <vector>
#include <queue>
#include <thread>
#include <mutex>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <sqlite3.h>
#include <sstream>
#include <regex>
#include "mavlink/common/mavlink.h"



using namespace std;

// Araç kontrolü için sabitler
struct VehicleConstants
{
    static constexpr double TARGET_THRESHOLD = 1.5;         // Hedefe varış mesafesi (metre)
    static constexpr double PATH_DEVIATION_THRESHOLD = 2.0; // Yoldan sapma eşiği (metre)
    static constexpr double LOOKAHEAD_DISTANCE = 3.0;       // İleri bakış mesafesi (metre)
    static constexpr double MAX_STEERING_ANGLE = 45.0;      // Maksimum direksiyon açısı (derece)
    static constexpr double BASE_SPEED = 600;               // Temel hız komutu
    static constexpr double MIN_SPEED = 200;                // Minimum hız
    static constexpr double MAX_SPEED = 800;                // Maksimum hız
    static constexpr int STOP_COMMAND = 500;                // Durma komutu
    static constexpr double UPDATE_INTERVAL = 0.1;          // Güncelleme aralığı (saniye)
    static constexpr double WAYPOINT_SPACING = 0.5;         // Waypoint arası mesafe (metre)
};

// GPS koordinat yapısı
struct GPSPoint
{
    double lat, lon;
    double timestamp;
    double heading;
    double speed;

    GPSPoint(double lat = 0, double lon = 0, double ts = 0, double h = 0, double s = 0)
        : lat(lat), lon(lon), timestamp(ts), heading(h), speed(s) {}

    bool isValid() const
    {
        return lat != 0 && lon != 0;
    }
};

// Yol noktası yapısı
struct Waypoint
{
    GPSPoint position;
    int waypoint_id;
    bool reached;

    Waypoint(const GPSPoint &pos, int id = 0)
        : position(pos), waypoint_id(id), reached(false) {}
};

// GeoJSON okuyucu sınıfı
class GeoJSONLoader
{
public:
    static GPSPoint loadTargetFromGeoJSON(const string &filename)
    {
        ifstream file(filename);
        if (!file.is_open())
        {
            cerr << "GeoJSON dosyası açılamadı: " << filename << endl;
            return GPSPoint();
        }

        // Dosyayı string olarak oku
        string json_content((istreambuf_iterator<char>(file)),
                            istreambuf_iterator<char>());
        file.close();

        cout << "GeoJSON dosyası okundu: " << filename << endl;

        // JSON'dan koordinatları parse et
        return parseCoordinatesFromJSON(json_content);
    }

private:
    static GPSPoint parseCoordinatesFromJSON(const string &json_content)
    {
        try
        {
            // "coordinates" alanını bul
            size_t coords_pos = json_content.find("\"coordinates\"");
            if (coords_pos == string::npos)
            {
                cerr << "GeoJSON'da 'coordinates' alanı bulunamadı!" << endl;
                return GPSPoint();
            }

            // Koordinat array'ini bul: [lon, lat]
            size_t bracket_start = json_content.find("[", coords_pos);
            if (bracket_start == string::npos)
            {
                cerr << "Koordinat array'i bulunamadı!" << endl;
                return GPSPoint();
            }

            size_t bracket_end = json_content.find("]", bracket_start);
            if (bracket_end == string::npos)
            {
                cerr << "Koordinat array'i kapatılamadı!" << endl;
                return GPSPoint();
            }

            // Array içeriğini al
            string coords_str = json_content.substr(bracket_start + 1,
                                                    bracket_end - bracket_start - 1);

            // Virgülle ayır
            size_t comma_pos = coords_str.find(",");
            if (comma_pos == string::npos)
            {
                cerr << "Koordinatlarda virgül bulunamadı!" << endl;
                return GPSPoint();
            }

            // Longitude ve Latitude'yi parse et
            string lon_str = coords_str.substr(0, comma_pos);
            string lat_str = coords_str.substr(comma_pos + 1);

            // Boşlukları temizle
            lon_str = trim(lon_str);
            lat_str = trim(lat_str);

            double longitude = stod(lon_str);
            double latitude = stod(lat_str);

            cout << "GeoJSON'dan koordinatlar parse edildi:" << endl;
            cout << "  Longitude: " << fixed << setprecision(8) << longitude << endl;
            cout << "  Latitude:  " << fixed << setprecision(8) << latitude << endl;

            return GPSPoint(latitude, longitude);
        }
        catch (const exception &e)
        {
            cerr << "GeoJSON parse hatası: " << e.what() << endl;
            return GPSPoint();
        }
    }

    static string trim(const string &str)
    {
        size_t start = str.find_first_not_of(" \t\n\r");
        if (start == string::npos)
            return "";

        size_t end = str.find_last_not_of(" \t\n\r");
        return str.substr(start, end - start + 1);
    }
};

// Araç kontrolü için yardımcı fonksiyonlar
class NavigationUtils
{
public:
    // İki GPS noktası arasındaki mesafeyi hesapla (Haversine formula)
    static double calculateDistance(const GPSPoint &p1, const GPSPoint &p2)
    {
        const double R = 6371000; // Dünya yarıçapı (metre)
        double lat1_rad = p1.lat * M_PI / 180.0;
        double lat2_rad = p2.lat * M_PI / 180.0;
        double delta_lat = (p2.lat - p1.lat) * M_PI / 180.0;
        double delta_lon = (p2.lon - p1.lon) * M_PI / 180.0;

        double a = sin(delta_lat / 2) * sin(delta_lat / 2) +
                   cos(lat1_rad) * cos(lat2_rad) *
                       sin(delta_lon / 2) * sin(delta_lon / 2);
        double c = 2 * atan2(sqrt(a), sqrt(1 - a));

        return R * c;
    }

    // İki nokta arasındaki bearing hesapla (derece) - DÜZELTİLDİ
    static double calculateBearing(const GPSPoint &from, const GPSPoint &to)
    {
        double lat1_rad = from.lat * M_PI / 180.0;
        double lat2_rad = to.lat * M_PI / 180.0;
        double delta_lon = (to.lon - from.lon) * M_PI / 180.0;

        double y = sin(delta_lon) * cos(lat2_rad);
        double x = cos(lat1_rad) * sin(lat2_rad) -
                   sin(lat1_rad) * cos(lat2_rad) * cos(delta_lon);

        double bearing = atan2(y, x) * 180.0 / M_PI;
        
        // Bearing'i 0-360 derece aralığına getir
        bearing = fmod(bearing + 360.0, 360.0);
        
        return bearing;
    }

    // Açı farkını hesapla (-180 ile +180 arasında) - DÜZELTİLDİ
    static double normalizeAngleDifference(double angle_diff)
    {
        // Açı farkını -180 ile +180 arasına getir
        while (angle_diff > 180.0)
            angle_diff -= 360.0;
        while (angle_diff < -180.0)
            angle_diff += 360.0;
        return angle_diff;
    }

    // Noktanın çizgi segmentine olan en yakın mesafesini hesapla
    static double distanceToLineSegment(const GPSPoint &point,
                                        const GPSPoint &line_start,
                                        const GPSPoint &line_end)
    {
        double A = point.lat - line_start.lat;
        double B = point.lon - line_start.lon;
        double C = line_end.lat - line_start.lat;
        double D = line_end.lon - line_start.lon;

        double dot = A * C + B * D;
        double len_sq = C * C + D * D;

        if (len_sq == 0)
        {
            return calculateDistance(point, line_start);
        }

        double param = dot / len_sq;

        GPSPoint closest;
        if (param < 0)
        {
            closest = line_start;
        }
        else if (param > 1)
        {
            closest = line_end;
        }
        else
        {
            closest.lat = line_start.lat + param * C;
            closest.lon = line_start.lon + param * D;
        }

        return calculateDistance(point, closest);
    }

    // İki nokta arasında waypoint'ler oluştur
    static vector<GPSPoint> generateWaypointsToTarget(const GPSPoint &start, const GPSPoint &target, double spacing_meters = 5.0)
    {
        vector<GPSPoint> waypoints;

        double total_distance = calculateDistance(start, target);
        int num_waypoints = max(2, static_cast<int>(total_distance / spacing_meters));

        cout << "Hedefe giden rota oluşturuluyor:" << endl;
        cout << "  Toplam mesafe: " << fixed << setprecision(1) << total_distance << " metre" << endl;
        cout << "  Waypoint sayısı: " << num_waypoints << endl;

        for (int i = 0; i <= num_waypoints; i++)
        {
            double ratio = static_cast<double>(i) / num_waypoints;

            // Linear interpolation
            double lat = start.lat + (target.lat - start.lat) * ratio;
            double lon = start.lon + (target.lon - start.lon) * ratio;

            waypoints.emplace_back(lat, lon);
        }

        return waypoints;
    }
};

// TCP komut gönderici
class TCPCommandSender
{
private:
    int sock_fd;
    struct sockaddr_in server_addr;
    bool connected;
    mutex send_mutex;
    queue<string> command_queue;
    thread sender_thread;
    bool running;

    void senderWorker()
    {
        while (running)
        {
            if (!command_queue.empty())
            {
                lock_guard<mutex> lock(send_mutex);
                if (!command_queue.empty())
                {
                    string command = command_queue.front();
                    command_queue.pop();

                    if (connected)
                    {
                        int result = send(sock_fd, command.c_str(), command.length(), 0);
                        if (result < 0)
                        {
                            cout << "TCP gönderim hatası: " << command << endl;
                            connected = false;
                        }
                        else
                        {
                            cout << "TCP komutu gönderildi: " << command.substr(0, command.length() - 1) << endl;
                        }
                    }
                }
            }
            this_thread::sleep_for(chrono::milliseconds(10));
        }
    }

public:
    TCPCommandSender() : connected(false), running(false) {}

    ~TCPCommandSender()
    {
        disconnect();
    }

    bool connect(const string &ip, int port)
    {
        sock_fd = socket(AF_INET, SOCK_STREAM, 0);
        if (sock_fd < 0)
        {
            cerr << "Socket oluşturulamadı!" << endl;
            return false;
        }

        server_addr.sin_family = AF_INET;
        server_addr.sin_port = htons(port);

        if (inet_pton(AF_INET, ip.c_str(), &server_addr.sin_addr) <= 0)
        {
            cerr << "Geçersiz IP adresi: " << ip << endl;
            close(sock_fd);
            return false;
        }

        if (::connect(sock_fd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0)
        {
            cerr << "TCP bağlantısı başarısız: " << ip << ":" << port << endl;
            close(sock_fd);
            return false;
        }

        connected = true;
        running = true;
        sender_thread = thread(&TCPCommandSender::senderWorker, this);

        cout << "TCP bağlantısı kuruldu: " << ip << ":" << port << endl;
        return true;
    }

    void disconnect()
    {
        if (running)
        {
            running = false;
            if (sender_thread.joinable())
            {
                sender_thread.join();
            }
        }

        if (connected)
        {
            close(sock_fd);
            connected = false;
            cout << "TCP bağlantısı kapatıldı." << endl;
        }
    }

    void sendCommand(const string &command)
    {
        if (connected)
        {
            lock_guard<mutex> lock(send_mutex);
            command_queue.push(command);
        }
    }

    bool isConnected() const { return connected; }
};

// Ana araç kontrol sınıfı
class VehicleController
{
private:
    TCPCommandSender tcp_sender;
    vector<Waypoint> path;
    GPSPoint current_position;
    GPSPoint target_position;
    int current_waypoint_index;
    bool mission_active;
    bool target_reached;
    mutex position_mutex;
    mutex path_mutex;

    // Kontrol parametreleri
    double current_speed;
    double current_steering;
    bool emergency_stop;

    // PID kontrol değişkenleri - YENİ EKLENEN
    double previous_error;
    double integral_error;
    bool heading_valid;

public:
    VehicleController() : current_waypoint_index(0), mission_active(false),
                          target_reached(false), current_speed(0),
                          current_steering(0), emergency_stop(false),
                          previous_error(0), integral_error(0), heading_valid(false) {}

    ~VehicleController()
    {
        stop();
    }

    bool initialize(const string &tcp_ip = "192.168.1.112", int tcp_port = 12345)
    {
        if (!tcp_sender.connect(tcp_ip, tcp_port))
        {
            cerr << "TCP bağlantısı kurulamadı!" << endl;
            return false;
        }

        cout << "Araç kontrolü başlatıldı." << endl;
        return true;
    }

    // GPS güncellemesi - DÜZELTİLDİ
    void updatePosition(const GPSPoint &new_position)
    {
        lock_guard<mutex> lock(position_mutex);
        
        // GPS verisinin geçerli olup olmadığını kontrol et
        if (!new_position.isValid()) {
            cout << "UYARI: Geçersiz GPS verisi!" << endl;
            return;
        }
        
        // Heading değerinin mantıklı olup olmadığını kontrol et
        if (new_position.heading < 0 || new_position.heading > 360) {
            cout << "UYARI: Geçersiz heading: " << new_position.heading << "°" << endl;
            // Heading dışında diğer verileri kullan
            current_position.lat = new_position.lat;
            current_position.lon = new_position.lon;
            current_position.timestamp = new_position.timestamp;
            current_position.speed = new_position.speed;
            heading_valid = false;
            // Heading'i önceki değerde bırak
        } else {
            current_position = new_position;
            heading_valid = true;
        }

        if (mission_active && !target_reached)
        {
            processNavigation();
        }
    }

    bool setTargetFromGeoJSON(const string &geojson_filename)
    {
        GPSPoint target = GeoJSONLoader::loadTargetFromGeoJSON(geojson_filename);

        if (!target.isValid())
        {
            cerr << "GeoJSON dosyasından geçerli hedef koordinatları alınamadı!" << endl;
            return false;
        }

        target_position = target;
        target_reached = false;

        cout << "Hedef GeoJSON dosyasından belirlendi:" << endl;
        cout << "  Latitude:  " << fixed << setprecision(8) << target.lat << endl;
        cout << "  Longitude: " << fixed << setprecision(8) << target.lon << endl;

        return true;
    }

    bool setTarget(const GPSPoint &target)
    {
        if (!target.isValid())
        {
            cerr << "Geçersiz hedef koordinatları!" << endl;
            return false;
        }

        target_position = target;
        target_reached = false;

        cout << "Hedef belirlendi: Lat=" << fixed << setprecision(6)
             << target.lat << ", Lon=" << target.lon << endl;

        return true;
    }

    bool generatePathToTarget()
    {
        if (!current_position.isValid())
        {
            cerr << "Mevcut konum bilinmiyor! GPS verisi bekleyin." << endl;
            return false;
        }

        if (!target_position.isValid())
        {
            cerr << "Hedef belirlenmemiş!" << endl;
            return false;
        }

        double distance_to_target = NavigationUtils::calculateDistance(current_position, target_position);
        cout << "Hedefe olan mesafe: " << fixed << setprecision(1) << distance_to_target << " metre" << endl;

        // Hedefe giden waypoint'leri oluştur
        vector<GPSPoint> waypoints = NavigationUtils::generateWaypointsToTarget(
            current_position, target_position, 2.0);

        return setPath(waypoints);
    }

    bool setPath(const vector<GPSPoint> &waypoints)
    {
        lock_guard<mutex> lock(path_mutex);
        path.clear();

        for (size_t i = 0; i < waypoints.size(); i++)
        {
            path.emplace_back(waypoints[i], i);
        }

        current_waypoint_index = 0;
        cout << "Yol planı yüklendi: " << path.size() << " waypoint" << endl;
        return true;
    }

    void startMission()
    {
        if (path.empty())
        {
            cerr << "Yol planı yok! Önce generatePathToTarget() çağırın." << endl;
            return;
        }

        if (!current_position.isValid())
        {
            cerr << "Mevcut konum bilinmiyor! GPS verisi bekleyin." << endl;
            return;
        }

        mission_active = true;
        target_reached = false;
        current_waypoint_index = 0;
        emergency_stop = false;
        
        // PID kontrol değişkenlerini sıfırla
        previous_error = 0;
        integral_error = 0;

        cout << "🚀 Misyon başlatıldı!" << endl;

        // İlk hareket komutunu gönder
        sendSpeedCommand(VehicleConstants::BASE_SPEED);
    }

    void stop()
    {
        mission_active = false;
        emergency_stop = true;

        sendSpeedCommand(VehicleConstants::STOP_COMMAND);
        cout << "Araç durduruldu." << endl;
    }

    void emergencyStop()
    {
        cout << "ACIL DURUM! Araç durduruluyor..." << endl;
        stop();
    }

    // Test için manuel heading ayarlama - YENİ EKLENEN
    void setManualHeading(double heading) {
        lock_guard<mutex> lock(position_mutex);
        current_position.heading = heading;
        heading_valid = true;
        cout << "Manuel heading ayarlandı: " << heading << "°" << endl;
    }

    // Kalibasyon test fonksiyonu - YENİ EKLENEN
    void testSteeringCalibration() {
        cout << "Direksiyon kalibrasyonu testi başlatılıyor..." << endl;
        
        // Düz git (100)
        sendSteeringCommand(600);
        cout << "Düz gidiş komutu gönderildi (100)" << endl;
        this_thread::sleep_for(chrono::seconds(3));
        
        // Düz git (100)
        sendSteeringCommand(500);
        cout << "dur komutu gönderildi (100)" << endl;
        this_thread::sleep_for(chrono::seconds(3));
        
        /*
        // Sola dön (50)  
        sendSteeringCommand(0);
        cout << "Sola dönüş komutu gönderildi (50)" << endl;
        this_thread::sleep_for(chrono::seconds(3));
        
        // Düz git (100)
        sendSteeringCommand(100);
        cout << "Düz gidiş komutu gönderildi (100)" << endl;
        this_thread::sleep_for(chrono::seconds(3));
        
        // Sağa dön (150)
        sendSteeringCommand(200);
        cout << "Sağa dönüş komutu gönderildi (150)" << endl;
        this_thread::sleep_for(chrono::seconds(3));
        
        // Düz git (100)
        sendSteeringCommand(600);
        cout << "Düz gidiş komutu gönderildi (100)" << endl;
        
        cout << "Kalibasyon testi tamamlandı." << endl;*/
    }

private:
    void processNavigation()
    {
        if (path.empty() || current_waypoint_index >= path.size())
        {
            completeMission();
            return;
        }

        // Mevcut hedefe olan mesafeyi kontrol et
        Waypoint &current_waypoint = path[current_waypoint_index];
        double distance_to_waypoint = NavigationUtils::calculateDistance(
            current_position, current_waypoint.position);

        // Hedefe ulaştık mı?
        if (distance_to_waypoint < VehicleConstants::TARGET_THRESHOLD)
        {
            current_waypoint.reached = true;
            current_waypoint_index++;

            cout << "Waypoint " << current_waypoint.waypoint_id << " tamamlandı. ";

            if (current_waypoint_index >= path.size())
            {
                completeMission();
                return;
            }
            else
            {
                cout << "Sonraki waypoint'e geçiliyor..." << endl;
            }
        }

        // Yoldan sapma kontrolü
        checkPathDeviation();

        // Direksiyon ve hız hesaplama
        calculateSteeringAndSpeed();
    }

    void checkPathDeviation()
    {
        if (current_waypoint_index == 0)
            return;

        // Önceki ve mevcut waypoint arasındaki çizgiye olan mesafeyi kontrol et
        const Waypoint &prev_waypoint = path[current_waypoint_index - 1];
        const Waypoint &current_waypoint = path[current_waypoint_index];

        double deviation = NavigationUtils::distanceToLineSegment(
            current_position, prev_waypoint.position, current_waypoint.position);

        if (deviation > VehicleConstants::PATH_DEVIATION_THRESHOLD)
        {
            cout << "Yoldan sapma tespit edildi: " << fixed << setprecision(2)
                 << deviation << "m. Rotaya dönülüyor..." << endl;

            // Hızı düşür
            current_speed = VehicleConstants::MIN_SPEED;
            sendSpeedCommand(current_speed);
        }
    }

    // Direksiyon ve hız hesaplama - TAMAMEN DÜZELTİLDİ
    void calculateSteeringAndSpeed()
    {
        if (current_waypoint_index >= path.size())
            return;

        const Waypoint &target_waypoint = path[current_waypoint_index];

        // Hedefe olan bearing hesapla
        double target_bearing = NavigationUtils::calculateBearing(
            current_position, target_waypoint.position);

        double heading_error = 0;

        // Heading değerinin geçerli olup olmadığını kontrol et
        if (!heading_valid || current_position.heading < 0 || current_position.heading > 360) {
            cout << "UYARI: Geçersiz heading değeri: " << current_position.heading << "°" << endl;
            // Eğer heading geçersizse, direksiyon değişikliği yapmayalım
            heading_error = 0;
        } else {
            // Mevcut heading ile farkı hesapla
            heading_error = NavigationUtils::normalizeAngleDifference(
                target_bearing - current_position.heading);
        }

        // PID kontrol kullan
        double kp = 0.3;    // Proportional gain daha yumuşak dönüş
        double ki = 0.01;    // Integral gain  integral terimi azalt
        double kd = 1.0;    // Derivative gain  ani değişiklik
        
        integral_error += heading_error * VehicleConstants::UPDATE_INTERVAL;
        double derivative_error = (heading_error - previous_error) / VehicleConstants::UPDATE_INTERVAL;
        
        double steering_angle = kp * heading_error + ki * integral_error + kd * derivative_error;
        previous_error = heading_error;

        // Direksiyon açısını sınırla
        steering_angle = max(-VehicleConstants::MAX_STEERING_ANGLE,
                             min(steering_angle, VehicleConstants::MAX_STEERING_ANGLE));

        // Direksiyon komut dönüşümünü düzelt
        // Negatif açılar sola, pozitif açılar sağa dönüş olmalı
        int steering_command = static_cast<int>(100 + (steering_angle / VehicleConstants::MAX_STEERING_ANGLE) * 50);
        steering_command = max(100, min(100, steering_command)); // 50-150 arası sınırla (daha az agresif)

        // Hız hesaplama - keskin dönüşlerde yavaşla
        double abs_steering = abs(steering_angle);
        if (abs_steering > 30.0)
        {
            current_speed = VehicleConstants::MIN_SPEED;
        }
        else if (abs_steering > 10.0)
        {
            current_speed = VehicleConstants::BASE_SPEED * 0.7;
        }
        else
        {
            current_speed = VehicleConstants::BASE_SPEED;
        }

        // Komutları gönder
        sendSteeringCommand(steering_command);
        sendSpeedCommand(current_speed);

        // Detaylı debug bilgisi
        cout << "=== NAV DEBUG ===" << endl;
        cout << "  Current pos: " << fixed << setprecision(8) << current_position.lat << ", " << current_position.lon << endl;
        cout << "  Target pos:  " << fixed << setprecision(8) << target_waypoint.position.lat << ", " << target_waypoint.position.lon << endl;
        cout << "  Current heading: " << current_position.heading << "° (valid: " << (heading_valid ? "YES" : "NO") << ")" << endl;
        cout << "  Target bearing:  " << target_bearing << "°" << endl;
        cout << "  Heading error:   " << heading_error << "°" << endl;
        cout << "  Steering angle:  " << steering_angle << "°" << endl;
        cout << "  Steering cmd:    " << steering_command << endl;
        cout << "  Speed:           " << (int)current_speed << endl;
        cout << "  Distance to wp:  " << NavigationUtils::calculateDistance(current_position, target_waypoint.position) << "m" << endl;
        cout << "=================" << endl;
    }

    void sendSpeedCommand(double speed)
    {
        int speed_cmd = static_cast<int>(speed);
        tcp_sender.sendCommand("SN" + to_string(speed_cmd) + "\nhız\n");
    }

    void sendSteeringCommand(int steering)
    {
        tcp_sender.sendCommand("SN" + to_string(steering) + "\n");
    }

    void completeMission()
    {
        mission_active = false;
        target_reached = true;

        // Aracı durdur
        sendSpeedCommand(VehicleConstants::STOP_COMMAND);

        cout << "🎯 MİSYON TAMAMLANDI! Hedefe ulaşıldı." << endl;
        cout << "Final konum: Lat=" << fixed << setprecision(6)
             << current_position.lat << ", Lon=" << current_position.lon << endl;

        // Hedefe olan final mesafeyi göster
        double final_distance = NavigationUtils::calculateDistance(current_position, target_position);
        cout << "Hedefe olan final mesafe: " << fixed << setprecision(2) << final_distance << " metre" << endl;
    }

public:
    // Durum bilgisi alma fonksiyonları
    bool isMissionActive() const { return mission_active; }
    bool isTargetReached() const { return target_reached; }
    int getCurrentWaypointIndex() const { return current_waypoint_index; }
    size_t getTotalWaypoints() const { return path.size(); }

    void printStatus() const
    {
        cout << "\n=== ARAÇ DURUMU ===" << endl;
        cout << "Konum: Lat=" << fixed << setprecision(6)
             << current_position.lat << ", Lon=" << current_position.lon << endl;
        cout << "Heading: " << current_position.heading << "° (valid: " << (heading_valid ? "YES" : "NO") << ")" << endl;
        cout << "Hız: " << current_position.speed << " m/s" << endl;
        cout << "Misyon aktif: " << (mission_active ? "EVET" : "HAYIR") << endl;
        cout << "Waypoint: " << current_waypoint_index << "/" << path.size() << endl;
        cout << "Hedef ulaşıldı: " << (target_reached ? "EVET" : "HAYIR") << endl;

        if (target_position.isValid() && current_position.isValid())
        {
            double remaining_distance = NavigationUtils::calculateDistance(current_position, target_position);
            cout << "Hedefe kalan mesafe: " << fixed << setprecision(2) << remaining_distance << " metre" << endl;
        }
        cout << "===================" << endl;
    }
};

// MAVLink GPS alıcı (mapping_system.cpp ile aynı)
class MAVLinkGPSReceiver
{
private:
    int sockfd;
    struct sockaddr_in server_addr, client_addr;
    bool connected;
    thread receiver_thread;
    mutex gps_mutex;
    GPSPoint latest_gps_data;
    bool new_data_available;
    static constexpr double heading_offset = 180.0; 

    void receiveData()
    {
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        mavlink_message_t msg;
        mavlink_status_t status;

        while (connected)
        {
            socklen_t client_len = sizeof(client_addr);
            int bytes_received = recvfrom(sockfd, buffer, sizeof(buffer), 0,
                                          (struct sockaddr *)&client_addr, &client_len);

            if (bytes_received > 0)
            {
                for (int i = 0; i < bytes_received; i++)
                {
                    if (mavlink_parse_char(MAVLINK_COMM_0, buffer[i], &msg, &status))
                    {
                        handleMAVLinkMessage(msg);
                    }
                }
            }

            this_thread::sleep_for(chrono::milliseconds(1));
        }
    }

    void handleMAVLinkMessage(const mavlink_message_t &msg)
    {
        if (msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT)
        {
            mavlink_global_position_int_t gps_msg;
            mavlink_msg_global_position_int_decode(&msg, &gps_msg);

            lock_guard<mutex> lock(gps_mutex);
            
            // MAVLink heading değerini kontrol et ve yazdır - YENİ EKLENEN
	    double heading_degrees = fmod(gps_msg.hdg / 100.0 + heading_offset, 360.0);
            cout << "MAVLink Heading alındı: " << heading_degrees << "°" << endl;
            
            latest_gps_data = GPSPoint(
                gps_msg.lat / 1e7,
                gps_msg.lon / 1e7,
                gps_msg.time_boot_ms / 1000.0,
                heading_degrees,
                sqrt(pow(gps_msg.vx / 100.0, 2) + pow(gps_msg.vy / 100.0, 2)));
            new_data_available = true;
        }
    }

public:
    MAVLinkGPSReceiver() : connected(false), new_data_available(false) {}

    ~MAVLinkGPSReceiver()
    {
        disconnect();
    }

    bool connect(const string &ip = "127.0.0.1", int port = 14550)
    {
        sockfd = socket(AF_INET, SOCK_DGRAM, 0);
        if (sockfd < 0)
            return false;

        memset(&server_addr, 0, sizeof(server_addr));
        server_addr.sin_family = AF_INET;
        server_addr.sin_addr.s_addr = INADDR_ANY;
        server_addr.sin_port = htons(port);

        if (bind(sockfd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0)
        {
            close(sockfd);
            return false;
        }

        connected = true;
        receiver_thread = thread(&MAVLinkGPSReceiver::receiveData, this);
        return true;
    }

    void disconnect()
    {
        if (connected)
        {
            connected = false;
            if (receiver_thread.joinable())
            {
                receiver_thread.join();
            }
            close(sockfd);
        }
    }

    bool hasNewData()
    {
        lock_guard<mutex> lock(gps_mutex);
        return new_data_available;
    }

    GPSPoint getLatestGPSData()
    {
        lock_guard<mutex> lock(gps_mutex);
        new_data_available = false;
        return latest_gps_data;
    }

    bool isConnected() const { return connected; }
};

// Test rotası oluşturucu
class RouteGenerator
{
public:
    static vector<GPSPoint> generateTestRoute(const GPSPoint &start, double distance_meters = 50.0)
    {
        vector<GPSPoint> route;

        // Basit kare rota oluştur
        double lat_offset = distance_meters / 111139.0; // 1 derece ≈ 111139 metre
        double lon_offset = distance_meters / (111139.0 * cos(start.lat * M_PI / 180.0));

        route.push_back(start);                                                             // Başlangıç
        route.push_back(GPSPoint(start.lat + lat_offset, start.lon, 0, 0, 0));              // Kuzey
        route.push_back(GPSPoint(start.lat + lat_offset, start.lon + lon_offset, 0, 0, 0)); // Kuzeydoğu
        route.push_back(GPSPoint(start.lat, start.lon + lon_offset, 0, 0, 0));              // Doğu
        route.push_back(start);                                                             // Başlangıça dön

        cout << "Test rotası oluşturuldu: " << route.size() << " waypoint" << endl;
        return route;
    }

    static vector<GPSPoint> loadRouteFromFile(const string &filename)
    {
        vector<GPSPoint> route;
        ifstream file(filename);

        if (!file.is_open())
        {
            cerr << "Rota dosyası açılamadı: " << filename << endl;
            return route;
        }

        string line;
        getline(file, line); // Header'ı atla

        while (getline(file, line))
        {
            if (line.empty())
                continue;

            // CSV parse: lat,lon,timestamp,heading,speed
            size_t pos = 0;
            vector<string> tokens;
            string token;

            while ((pos = line.find(',')) != string::npos)
            {
                token = line.substr(0, pos);
                tokens.push_back(token);
                line.erase(0, pos + 1);
            }
            tokens.push_back(line);

            if (tokens.size() >= 2)
            {
                double lat = stod(tokens[0]);
                double lon = stod(tokens[1]);
                double heading = tokens.size() > 3 ? stod(tokens[3]) : 0;
                double speed = tokens.size() > 4 ? stod(tokens[4]) : 0;

                route.emplace_back(lat, lon, 0, heading, speed);
            }
        }

        cout << "Rota dosyasından yüklendi: " << route.size() << " waypoint" << endl;
        return route;
    }
};

// Ana program
int main(int argc, char *argv[])
{
    try
    {
        cout << "HAREKETE BAŞLIYORUZ🚗" << endl;
        cout << "=======================================================================" << endl;

        // Komut satırı argümanlarını kontrol et
        if (argc > 2 && string(argv[2]) == "--test-steering") {
            cout << "Direksiyon kalibrasyonu test modu..." << endl;
            VehicleController controller;
            if (!controller.initialize("192.168.1.112", 12345)) {
                cerr << "TCP bağlantısı kurulamadı!" << endl;
                return -1;
            }
            controller.testSteeringCalibration();
            return 0;
        }

        VehicleController controller;
        MAVLinkGPSReceiver gps_receiver;

        // TCP bağlantısını kur
        if (!controller.initialize("192.168.1.112", 12345))
        {
            cerr << "Araç kontrolü başlatılamadı!" << endl;
            return -1;
        }

        // MAVLink GPS bağlantısını kur
        if (!gps_receiver.connect("127.0.0.1", 14550))
        {
            cerr << "GPS bağlantısı kurulamadı!" << endl;
            return -1;
        }

        cout << "GPS verisi bekleniyor..." << endl;

        // İlk GPS verisini bekle
        GPSPoint initial_position;
        int gps_wait_counter = 0;
        while (!initial_position.isValid())
        {
            if (gps_receiver.hasNewData())
            {
                initial_position = gps_receiver.getLatestGPSData();
                controller.updatePosition(initial_position);
                cout << "İlk GPS konumu alındı: Lat=" << fixed << setprecision(6)
                     << initial_position.lat << ", Lon=" << initial_position.lon 
                     << ", Heading=" << initial_position.heading << "°" << endl;
            }
            
            gps_wait_counter++;
            if (gps_wait_counter > 300) { // 30 saniye bekle
                cerr << "GPS verisi alınamadı! Test moduna geçiliyor..." << endl;
                // Test için varsayılan konum
                initial_position = GPSPoint(41.0082, 28.9784, 0, 90.0, 0); // İstanbul koordinatları
                controller.updatePosition(initial_position);
                controller.setManualHeading(90.0); // Doğu yönü
                break;
            }
            
            this_thread::sleep_for(chrono::milliseconds(100));
        }

        // GeoJSON dosyasından hedefi yükle
        string geojson_filename = "target.geojson";
        if (argc > 1)
        {
            geojson_filename = argv[1];
        }

        cout << "\nGeoJSON hedef dosyası yükleniyor: " << geojson_filename << endl;

        if (!controller.setTargetFromGeoJSON(geojson_filename))
        {
            cerr << "GeoJSON hedef dosyası yüklenemedi!" << endl;
            cerr << "Alternatif olarak test rotası oluşturuluyor..." << endl;

            // Test rotası oluştur
            vector<GPSPoint> route = RouteGenerator::generateTestRoute(initial_position, 30.0);
            if (route.empty())
            {
                cerr << "Test rotası da oluşturulamadı!" << endl;
                return -1;
            }
            controller.setPath(route);
        }
        else
        {
            // GeoJSON'dan hedef yüklendi, şimdi rotayı oluştur
            cout << "Hedefe giden rota oluşturuluyor..." << endl;
            if (!controller.generatePathToTarget())
            {
                cerr << "Hedefe giden rota oluşturulamadı!" << endl;
                return -1;
            }
        }

        cout << "\n🚀 Misyon başlatılıyor..." << endl;
        cout << "Durdurmak için Ctrl+C kullanın." << endl;
        cout << "Debug bilgileri otomatik olarak yazdırılacak." << endl;

        // Misyonu başlat
        controller.startMission();

        // Ana kontrol döngüsü
        auto last_status_print = chrono::steady_clock::now();
        int loop_counter = 0;

        while (controller.isMissionActive() && !controller.isTargetReached())
        {
            // GPS güncellemesi
            if (gps_receiver.hasNewData())
            {
                GPSPoint current_gps = gps_receiver.getLatestGPSData();
                controller.updatePosition(current_gps);
            }

            // Her 5 saniyede bir durum bilgisi yazdır
            auto now = chrono::steady_clock::now();
            if (chrono::duration_cast<chrono::seconds>(now - last_status_print).count() >= 5)
            {
                controller.printStatus();
                last_status_print = now;
            }

            // Her 50 döngüde bir (yaklaşık 5 saniye) debug bilgisi yazdır
            loop_counter++;
            if (loop_counter % 50 == 0) {
                cout << "Kontrol döngüsü çalışıyor... (" << loop_counter << ")" << endl;
            }

            this_thread::sleep_for(chrono::milliseconds(static_cast<int>(VehicleConstants::UPDATE_INTERVAL * 1000)));
        }

        if (controller.isTargetReached())
        {
            cout << "\n🎉 MİSYON BAŞARIYLA TAMAMLANDI! 🎉" << endl;
            cout << "GeoJSON dosyasından yüklenen hedefe başarıyla ulaşıldı!" << endl;
        }
        else
        {
            cout << "\n⚠️ Misyon durduruldu." << endl;
        }

        // Son durum bilgisi
        controller.printStatus();

        // Temizlik
        controller.stop();
        gps_receiver.disconnect();
    }
    catch (const exception &e)
    {
        cerr << "Hata: " << e.what() << endl;
        return -1;
    }

    return 0;
}
    
