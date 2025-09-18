#include <iostream>
#include <vector>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <cmath>
#include <fstream>
#include <chrono>
#include <thread>
#include <mutex>
#include <iomanip>
#include <cstring>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <sqlite3.h>
#include <eigen3/Eigen/Dense>
#include <opencv2/opencv.hpp>
#include "mavlink/common/mavlink.h"


using namespace std;
using namespace cv;
using namespace Eigen;

// Sabitler
struct Constants
{
    static constexpr double RTK_LAT = 41.4546462;
    static constexpr double RTK_LON = 31.7677304;
    static constexpr double DELTA = 0.0005;
    static constexpr int WIDTH = 1200;
    static constexpr int HEIGHT = 1200;
    static constexpr int GRID_SIZE = 12;
    static constexpr int CELL_COUNT = WIDTH / GRID_SIZE;
    static constexpr double MAP_MIN_LAT = RTK_LAT - DELTA;
    static constexpr double MAP_MAX_LAT = RTK_LAT + DELTA;
    static constexpr double MAP_MIN_LON = RTK_LON - DELTA;
    static constexpr double MAP_MAX_LON = RTK_LON + DELTA;
    static constexpr double MAX_MOVE_DISTANCE = 3.5;    // metre
    static constexpr double UPDATE_INTERVAL = 0.1;      // saniye
    static constexpr double MIN_DISTANCE_TO_SAVE = 0.5; // minimum kaydetme mesafesi
    static constexpr double PROCESS_NOISE = 0.1;
    static constexpr double MEASUREMENT_NOISE = 5.0;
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
};

// Grid koordinat yapısı
struct GridPoint
{
    int x, y;
    GridPoint(int x = 0, int y = 0) : x(x), y(y) {}

    bool operator==(const GridPoint &other) const
    {
        return x == other.x && y == other.y;
    }
};

// Grid hash fonksiyonu
struct GridPointHash
{
    size_t operator()(const GridPoint &p) const
    {
        return hash<int>()(p.x) ^ (hash<int>()(p.y) << 1);
    }
};

// Kalman Filtresi - 2D GPS konum ve hız için
class MyKalmanFilter
{
private:
    VectorXd x; // State vector [lat, lon, v_lat, v_lon]
    MatrixXd P; // Error covariance
    MatrixXd F; // State transition model
    MatrixXd H; // Observation model
    MatrixXd Q; // Process noise covariance
    MatrixXd R; // Observation noise covariance
    double dt;
    bool initialized;

public:
    MyKalmanFilter(double update_interval = Constants::UPDATE_INTERVAL)
        : dt(update_interval), initialized(false)
    {

        x = VectorXd::Zero(4);
        P = MatrixXd::Identity(4, 4) * 1e-6;

        F = MatrixXd::Identity(4, 4);
        F(0, 2) = dt;
        F(1, 3) = dt;

        H = MatrixXd::Zero(2, 4);
        H(0, 0) = 1;
        H(1, 1) = 1;

        Q = MatrixXd::Identity(4, 4) * 1e-8;

        double measurement_noise_deg = 0.5 / 111139.0;
        R = MatrixXd::Identity(2, 2) * (measurement_noise_deg * measurement_noise_deg);
    }

    void predict()
    {
        if (!initialized)
            return;

        x = F * x;
        P = F * P * F.transpose() + Q;
    }

    void update(const GPSPoint &measurement)
    {
        VectorXd z(2);
        z << measurement.lat, measurement.lon;

        if (!initialized)
        {
            x << measurement.lat, measurement.lon, 0, 0;
            initialized = true;
            return;
        }

        VectorXd y = z - H * x;
        
        double innovation_distance = sqrt(y(0)*y(0) + y(1)*y(1)) * 111139.0 ;
        
        cout << "Ham GPS: " << fixed << setprecision(8) << measurement.lat << "," << measurement.lon << "|Innovation: " 
        << setprecision(3) << innovation_distance << "m" << endl;
        
        MatrixXd S = H * P * H.transpose() + R;
        MatrixXd K = P * H.transpose() * S.inverse();

        x = x + K * y;
        P = (MatrixXd::Identity(4, 4) - K * H) * P;
        
        cout << "Filtrelenmiş: " << setprecision(8) << x(0) << "," << x(1) << endl;
    }

    GPSPoint getFilteredPosition() const
    {
        if (!initialized)
            return GPSPoint();
        return GPSPoint(x(0), x(1), 0, 0, sqrt(x(2) * x(2) + x(3) * x(3)));
    }

    bool isInitialized() const { return initialized; }
};

// Koordinat dönüştürücü
class CoordinateConverter
{
public:
    static Point2i gpsToPixel(double lat, double lon)
    {
        int x = static_cast<int>((lon - Constants::MAP_MIN_LON) /
                                 (Constants::MAP_MAX_LON - Constants::MAP_MIN_LON) * Constants::WIDTH);
        int y = static_cast<int>((Constants::MAP_MAX_LAT - lat) /
                                 (Constants::MAP_MAX_LAT - Constants::MAP_MIN_LAT) * Constants::HEIGHT);

        x = max(0, min(x, Constants::WIDTH - 1));
        y = max(0, min(y, Constants::HEIGHT - 1));
        return Point2i(x, y);
    }

    static GridPoint pixelToGrid(int x, int y)
    {
        return GridPoint(x / Constants::GRID_SIZE, y / Constants::GRID_SIZE);
    }

    static Point2i gridToPixel(const GridPoint &grid)
    {
        return Point2i(grid.x * Constants::GRID_SIZE + Constants::GRID_SIZE / 2,
                       grid.y * Constants::GRID_SIZE + Constants::GRID_SIZE / 2);
    }

    static GPSPoint pixelToGPS(int x, int y)
    {
        double lon = Constants::MAP_MIN_LON +
                     (static_cast<double>(x) / Constants::WIDTH) *
                         (Constants::MAP_MAX_LON - Constants::MAP_MIN_LON);
        double lat = Constants::MAP_MAX_LAT -
                     (static_cast<double>(y) / Constants::HEIGHT) *
                         (Constants::MAP_MAX_LAT - Constants::MAP_MIN_LAT);
        return GPSPoint(lat, lon);
    }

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
};

// Veritabanı yöneticisi
class DatabaseManager
{
private:
    sqlite3 *db;
    mutex db_mutex;

public:
    DatabaseManager(const string &db_path = "mapping_data.db")
    {
        int rc = sqlite3_open(db_path.c_str(), &db);
        if (rc)
        {
            cerr << "Veritabanı açılamadı: " << sqlite3_errmsg(db) << endl;
            exit(1);
        }

        createTables();
    }

    ~DatabaseManager()
    {
        sqlite3_close(db);
    }

    void createTables()
    {
        const char *create_routes_table = R"(
            CREATE TABLE IF NOT EXISTS routes (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                route_name TEXT NOT NULL,
                created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
            );
        )";

        const char *create_waypoints_table = R"(
            CREATE TABLE IF NOT EXISTS waypoints (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                route_id INTEGER,
                lat REAL NOT NULL,
                lon REAL NOT NULL,
                timestamp REAL NOT NULL,
                heading REAL,
                speed REAL,
                filtered_lat REAL,
                filtered_lon REAL,
                FOREIGN KEY(route_id) REFERENCES routes(id)
            );
        )";

        const char *create_grid_coverage_table = R"(
            CREATE TABLE IF NOT EXISTS grid_coverage (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                grid_x INTEGER NOT NULL,
                grid_y INTEGER NOT NULL,
                visit_count INTEGER DEFAULT 1,
                first_visit TIMESTAMP DEFAULT CURRENT_TIMESTAMP,
                last_visit TIMESTAMP DEFAULT CURRENT_TIMESTAMP,
                UNIQUE(grid_x, grid_y)
            );
        )";

        lock_guard<mutex> lock(db_mutex);
        sqlite3_exec(db, create_routes_table, nullptr, nullptr, nullptr);
        sqlite3_exec(db, create_waypoints_table, nullptr, nullptr, nullptr);
        sqlite3_exec(db, create_grid_coverage_table, nullptr, nullptr, nullptr);
    }

    int createRoute(const string &route_name)
    {
        lock_guard<mutex> lock(db_mutex);

        const char *sql = "INSERT INTO routes (route_name) VALUES (?);";
        sqlite3_stmt *stmt;

        sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr);
        sqlite3_bind_text(stmt, 1, route_name.c_str(), -1, SQLITE_STATIC);
        sqlite3_step(stmt);
        sqlite3_finalize(stmt);

        return sqlite3_last_insert_rowid(db);
    }

    void saveWaypoint(int route_id, const GPSPoint &raw, const GPSPoint &filtered)
    {
        lock_guard<mutex> lock(db_mutex);

        const char *sql = R"(
            INSERT INTO waypoints (route_id, lat, lon, timestamp, heading, speed, filtered_lat, filtered_lon)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?);
        )";

        sqlite3_stmt *stmt;
        sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr);
        sqlite3_bind_int(stmt, 1, route_id);
        sqlite3_bind_double(stmt, 2, raw.lat);
        sqlite3_bind_double(stmt, 3, raw.lon);
        sqlite3_bind_double(stmt, 4, raw.timestamp);
        sqlite3_bind_double(stmt, 5, raw.heading);
        sqlite3_bind_double(stmt, 6, raw.speed);
        sqlite3_bind_double(stmt, 7, filtered.lat);
        sqlite3_bind_double(stmt, 8, filtered.lon);
        sqlite3_step(stmt);
        sqlite3_finalize(stmt);
    }

    void updateGridCoverage(const GridPoint &grid)
    {
        lock_guard<mutex> lock(db_mutex);

        const char *sql = R"(
            INSERT INTO grid_coverage (grid_x, grid_y, visit_count, first_visit, last_visit)
            VALUES (?, ?, 1, CURRENT_TIMESTAMP, CURRENT_TIMESTAMP)
            ON CONFLICT(grid_x, grid_y) DO UPDATE SET
                visit_count = visit_count + 1,
                last_visit = CURRENT_TIMESTAMP;
        )";

        sqlite3_stmt *stmt;
        sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr);
        sqlite3_bind_int(stmt, 1, grid.x);
        sqlite3_bind_int(stmt, 2, grid.y);
        sqlite3_step(stmt);
        sqlite3_finalize(stmt);
    }

    vector<GPSPoint> getRouteWaypoints(int route_id)
    {
        lock_guard<mutex> lock(db_mutex);
        vector<GPSPoint> waypoints;

        const char *sql = R"(
            SELECT filtered_lat, filtered_lon, timestamp, heading, speed 
            FROM waypoints WHERE route_id = ? ORDER BY timestamp;
        )";

        sqlite3_stmt *stmt;
        sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr);
        sqlite3_bind_int(stmt, 1, route_id);

        while (sqlite3_step(stmt) == SQLITE_ROW)
        {
            GPSPoint point;
            point.lat = sqlite3_column_double(stmt, 0);
            point.lon = sqlite3_column_double(stmt, 1);
            point.timestamp = sqlite3_column_double(stmt, 2);
            point.heading = sqlite3_column_double(stmt, 3);
            point.speed = sqlite3_column_double(stmt, 4);
            waypoints.push_back(point);
        }

        sqlite3_finalize(stmt);
        return waypoints;
    }

    unordered_map<GridPoint, int, GridPointHash> getGridCoverage()
    {
        lock_guard<mutex> lock(db_mutex);
        unordered_map<GridPoint, int, GridPointHash> coverage;

        const char *sql = "SELECT grid_x, grid_y, visit_count FROM grid_coverage;";
        sqlite3_stmt *stmt;
        sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr);

        while (sqlite3_step(stmt) == SQLITE_ROW)
        {
            GridPoint grid(sqlite3_column_int(stmt, 0), sqlite3_column_int(stmt, 1));
            int count = sqlite3_column_int(stmt, 2);
            coverage[grid] = count;
        }

        sqlite3_finalize(stmt);
        return coverage;
    }
};

// A* algoritması için düğüm yapısı
struct AStarNode
{
    GridPoint pos;
    double g_cost, h_cost;
    GridPoint parent;

    double f_cost() const { return g_cost + h_cost; }

    bool operator>(const AStarNode &other) const
    {
        return f_cost() > other.f_cost();
    }
};

// Yol planlayıcı
class PathPlanner
{
private:
    unordered_set<GridPoint, GridPointHash> obstacles;

    double heuristic(const GridPoint &a, const GridPoint &b)
    {
        return sqrt(pow(a.x - b.x, 2) + pow(a.y - b.y, 2));
    }

    vector<GridPoint> getNeighbors(const GridPoint &pos)
    {
        vector<GridPoint> neighbors;
        const int dirs[][2] = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

        for (const auto &dir : dirs)
        {
            GridPoint neighbor(pos.x + dir[0], pos.y + dir[1]);
            if (neighbor.x >= 0 && neighbor.x < Constants::CELL_COUNT &&
                neighbor.y >= 0 && neighbor.y < Constants::CELL_COUNT &&
                obstacles.find(neighbor) == obstacles.end())
            {
                neighbors.push_back(neighbor);
            }
        }
        return neighbors;
    }

public:
    void addObstacle(const GridPoint &pos)
    {
        obstacles.insert(pos);
    }

    void removeObstacle(const GridPoint &pos)
    {
        obstacles.erase(pos);
    }

    vector<GridPoint> findPath(const GridPoint &start, const GridPoint &goal)
    {
        priority_queue<AStarNode, vector<AStarNode>, greater<AStarNode>> open_set;
        unordered_map<GridPoint, double, GridPointHash> g_costs;
        unordered_map<GridPoint, GridPoint, GridPointHash> came_from;

        AStarNode start_node{start, 0, heuristic(start, goal), GridPoint(-1, -1)};
        open_set.push(start_node);
        g_costs[start] = 0;

        while (!open_set.empty())
        {
            AStarNode current = open_set.top();
            open_set.pop();

            if (current.pos.x == goal.x && current.pos.y == goal.y)
            {
                // Yolu yeniden oluştur
                vector<GridPoint> path;
                GridPoint current_pos = goal;

                while (!(current_pos.x == start.x && current_pos.y == start.y))
                {
                    path.push_back(current_pos);
                    current_pos = came_from[current_pos];
                }
                path.push_back(start);
                reverse(path.begin(), path.end());
                return path;
            }

            for (const GridPoint &neighbor : getNeighbors(current.pos))
            {
                double cost = (abs(neighbor.x - current.pos.x) + abs(neighbor.y - current.pos.y) == 2) ? 1.414 : 1.0;
                double tentative_g = current.g_cost + cost;

                if (g_costs.find(neighbor) == g_costs.end() || tentative_g < g_costs[neighbor])
                {
                    came_from[neighbor] = current.pos;
                    g_costs[neighbor] = tentative_g;

                    AStarNode neighbor_node{neighbor, tentative_g, heuristic(neighbor, goal), current.pos};
                    open_set.push(neighbor_node);
                }
            }
        }

        return {}; // Yol bulunamadı
    }
};

// Haritalama sistemi ana sınıfı
class MappingSystem
{
private:
    MyKalmanFilter kalman_filter;
    DatabaseManager db_manager;
    PathPlanner path_planner;

    int current_route_id;
    GPSPoint last_saved_position;
    bool last_position_saved;

    // Görselleştirme
    Mat map_image;
    mutex map_mutex;

public:
    MappingSystem() : last_position_saved(false)
    {
        current_route_id = db_manager.createRoute("Route_" +
                                                  to_string(chrono::system_clock::now().time_since_epoch().count()));

        map_image = Mat::ones(Constants::HEIGHT, Constants::WIDTH, CV_8UC3) * 255;

        cout << "Haritalama sistemi başlatıldı. Rota ID: " << current_route_id << endl;
    }

    void processGPSData(const GPSPoint &raw_gps)
    {
        // Kalman filtresi ile konum filtreleme
        kalman_filter.predict();
        kalman_filter.update(raw_gps);

        if (!kalman_filter.isInitialized())
        {
            return;
        }
        
        GPSPoint filtered_gps = kalman_filter.getFilteredPosition();

        // Outlier kontrolü
        if (last_position_saved)
        {
            double distance = CoordinateConverter::calculateDistance(last_saved_position, filtered_gps);
            if (distance > Constants::MAX_MOVE_DISTANCE)
            {
                cout << "Outlier tespit edildi: " << distance << "m, atlaniyor..." << endl;
                return;
            }
        }

        // Minimum mesafe kontrolü
        bool should_save = true;
        if (last_position_saved)
        {
            double distance = CoordinateConverter::calculateDistance(last_saved_position, filtered_gps);
            should_save = (distance >= Constants::MIN_DISTANCE_TO_SAVE);
        }

        if (should_save)
        {
            // Veritabanına kaydet
            db_manager.saveWaypoint(current_route_id, raw_gps, filtered_gps);

            // Grid coverage güncelle
            Point2i pixel = CoordinateConverter::gpsToPixel(filtered_gps.lat, filtered_gps.lon);
            GridPoint grid = CoordinateConverter::pixelToGrid(pixel.x, pixel.y);
            db_manager.updateGridCoverage(grid);

            last_saved_position = filtered_gps;
            last_position_saved = true;

            cout << "Konum kaydedildi: " << fixed << setprecision(6)
                 << "Lat=" << filtered_gps.lat << ", Lon=" << filtered_gps.lon
                 << ", Grid=(" << grid.x << "," << grid.y << ")" << endl;
        }

        // Haritayı güncelle
        updateMap();
    }

    void updateMap()
    {
        lock_guard<mutex> lock(map_mutex);

        // Haritayı temizle
        map_image = Mat::ones(Constants::HEIGHT, Constants::WIDTH, CV_8UC3) * 255;

        // Grid çizgileri
        for (int i = 0; i <= Constants::CELL_COUNT; i++)
        {
            int pos = i * Constants::GRID_SIZE;
            line(map_image, Point(pos, 0), Point(pos, Constants::HEIGHT), Scalar(200, 200, 200), 1);
            line(map_image, Point(0, pos), Point(Constants::WIDTH, pos), Scalar(200, 200, 200), 1);
        }

        // Grid coverage görselleştirme
        auto coverage = db_manager.getGridCoverage();
        for (const auto &[grid, count] : coverage)
        {
            Point2i pixel = CoordinateConverter::gridToPixel(grid);
            int intensity = min(255, 50 + count * 20);
            Scalar color(intensity, 255 - intensity / 2, 100);

            rectangle(map_image,
                      Point(pixel.x - Constants::GRID_SIZE / 2, pixel.y - Constants::GRID_SIZE / 2),
                      Point(pixel.x + Constants::GRID_SIZE / 2, pixel.y + Constants::GRID_SIZE / 2),
                      color, -1);
        }

        // Rota çizimi
        vector<GPSPoint> waypoints = db_manager.getRouteWaypoints(current_route_id);
        for (size_t i = 1; i < waypoints.size(); i++)
        {
            Point2i p1 = CoordinateConverter::gpsToPixel(waypoints[i - 1].lat, waypoints[i - 1].lon);
            Point2i p2 = CoordinateConverter::gpsToPixel(waypoints[i].lat, waypoints[i].lon);
            line(map_image, p1, p2, Scalar(0, 0, 255), 2);
        }

        // RTK referans noktası
        Point2i rtk_pos = CoordinateConverter::gpsToPixel(Constants::RTK_LAT, Constants::RTK_LON);
        circle(map_image, rtk_pos, 8, Scalar(255, 0, 0), -1);

        // Mevcut konum
        if (last_position_saved)
        {
            Point2i current_pos = CoordinateConverter::gpsToPixel(last_saved_position.lat, last_saved_position.lon);
            circle(map_image, current_pos, 6, Scalar(0, 255, 0), -1);
        }

        // Bilgi metni
        putText(map_image, "Rota ID: " + to_string(current_route_id),
                Point(10, 30), FONT_HERSHEY_SIMPLEX, 0.7, Scalar(0, 0, 0), 2);
        putText(map_image, "Toplam waypoint: " + to_string(waypoints.size()),
                Point(10, 60), FONT_HERSHEY_SIMPLEX, 0.7, Scalar(0, 0, 0), 2);
        putText(map_image, "Kaplanan grid: " + to_string(coverage.size()),
                Point(10, 90), FONT_HERSHEY_SIMPLEX, 0.7, Scalar(0, 0, 0), 2);
    }

    Mat getMapImage()
    {
        lock_guard<mutex> lock(map_mutex);
        return map_image.clone();
    }

    vector<GridPoint> planPath(const GPSPoint &start, const GPSPoint &goal)
    {
        Point2i start_pixel = CoordinateConverter::gpsToPixel(start.lat, start.lon);
        Point2i goal_pixel = CoordinateConverter::gpsToPixel(goal.lat, goal.lon);

        GridPoint start_grid = CoordinateConverter::pixelToGrid(start_pixel.x, start_pixel.y);
        GridPoint goal_grid = CoordinateConverter::pixelToGrid(goal_pixel.x, goal_pixel.y);

        return path_planner.findPath(start_grid, goal_grid);
    }

    void exportRoute(const string &filename)
    {
        vector<GPSPoint> waypoints = db_manager.getRouteWaypoints(current_route_id);

        ofstream file(filename);
        file << "lat,lon,timestamp,heading,speed\n";

        for (const auto &point : waypoints)
        {
            file << fixed << setprecision(8) << point.lat << ","
                 << point.lon << "," << point.timestamp << ","
                 << point.heading << "," << point.speed << "\n";
        }

        cout << "Rota " << filename << " dosyasına aktarıldı." << endl;
    }
};

// MAVLink GPS veri alıcısı (gerçek kullanım)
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
        switch (msg.msgid)
        {
        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
        {
            mavlink_global_position_int_t gps_msg;
            mavlink_msg_global_position_int_decode(&msg, &gps_msg);

            lock_guard<mutex> lock(gps_mutex);
            latest_gps_data = GPSPoint(
                gps_msg.lat / 1e7,                                            // Latitude (degrees)
                gps_msg.lon / 1e7,                                            // Longitude (degrees)
                gps_msg.time_boot_ms / 1000.0,                                // Timestamp (seconds)
                gps_msg.hdg / 100.0,                                          // Heading (degrees)
                sqrt(pow(gps_msg.vx / 100.0, 2) + pow(gps_msg.vy / 100.0, 2)) // Speed (m/s)
            );
            new_data_available = true;

            cout << "MAVLink GPS alindi: Lat=" << fixed << setprecision(6)
                 << latest_gps_data.lat << ", Lon=" << latest_gps_data.lon
                 << ", Hdg=" << latest_gps_data.heading << "°" << endl;
            break;
        }

        case MAVLINK_MSG_ID_GPS_RAW_INT:
        {
            mavlink_gps_raw_int_t gps_raw;
            mavlink_msg_gps_raw_int_decode(&msg, &gps_raw);

            cout << "GPS RAW - Satellites: " << (int)gps_raw.satellites_visible
                 << ", Fix: " << (int)gps_raw.fix_type << endl;
            break;
        }

        default:
            // Diğer mesajları ignore et
            break;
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
        {
            cerr << "Socket oluşturulamadı!" << endl;
            return false;
        }

        memset(&server_addr, 0, sizeof(server_addr));
        server_addr.sin_family = AF_INET;
        server_addr.sin_addr.s_addr = INADDR_ANY;
        server_addr.sin_port = htons(port);

        if (bind(sockfd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0)
        {
            cerr << "Socket bind hatası!" << endl;
            close(sockfd);
            return false;
        }

        connected = true;
        receiver_thread = thread(&MAVLinkGPSReceiver::receiveData, this);

        cout << "MAVLink bağlantısı kuruldu - " << ip << ":" << port << endl;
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
            cout << "MAVLink bağlantısı kesildi." << endl;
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

    bool isConnected() const
    {
        return connected;
    }
};

// Simülasyon GPS verisi üretici (test amaçlı - MAVLink yokken)
class GPSSimulator
{
private:
    double current_lat, current_lon;
    double time_counter;

public:
    GPSSimulator() : current_lat(Constants::RTK_LAT), current_lon(Constants::RTK_LON), time_counter(0) {}

    GPSPoint generateGPSData()
    {
        // Basit spiral hareket simülasyonu
        time_counter += Constants::UPDATE_INTERVAL;
        double radius = time_counter * 0.00001;
        double angle = time_counter * 0.5;

        current_lat = Constants::RTK_LAT + radius * cos(angle);
        current_lon = Constants::RTK_LON + radius * sin(angle);

        // Gürültü ekle
        current_lat += (rand() % 200 - 100) * 0.000001;
        current_lon += (rand() % 200 - 100) * 0.000001;

        return GPSPoint(current_lat, current_lon, time_counter, angle * 180 / M_PI, 2.0);
    }
};

// Ana program - Gerçek MAVLink kullanımı
int main(int argc, char *argv[])
{
    try
    {
        MappingSystem mapping_system;

        cout << "GPS Haritalama ve Rota Planlama Sistemi" << endl;
        cout << "Çıkmak için ESC tuşuna basın." << endl;

        // Komut satırı argümanlarını kontrol et
        bool use_simulator = (argc > 1 && string(argv[1]) == "--simulator");

        if (use_simulator)
        {
            cout << "*** SİMÜLATÖR MODU ***" << endl;
            GPSSimulator gps_simulator;

            while (true)
            {
                GPSPoint gps_data = gps_simulator.generateGPSData();
                mapping_system.processGPSData(gps_data);

                Mat map_img = mapping_system.getMapImage();
                imshow("GPS Haritalama Sistemi", map_img);

                int key = waitKey(static_cast<int>(Constants::UPDATE_INTERVAL * 1000));
                if (key == 27)
                    break; // ESC

                static int counter = 0;
                if (++counter % 100 == 0)
                {
                    cout << "Simülatör çalışıyor... (" << counter / 10 << " saniye)" << endl;
                }
            }
        }
        else
        {
            cout << "*** GERÇEK MAVLink MODU ***" << endl;
            MAVLinkGPSReceiver mavlink_receiver;

            // MAVLink bağlantısını kur
            if (!mavlink_receiver.connect("127.0.0.1", 14550))
            {
                cerr << "MAVLink bağlantısı kurulamadı!" << endl;
                return -1;
            }

            cout << "MAVLink bağlantısı kuruldu. GPS verisi bekleniyor..." << endl;

            int no_data_counter = 0;
            const int MAX_NO_DATA_TIMEOUT = 50; // 5 saniye timeout

            while (true)
            {
                if (mavlink_receiver.hasNewData())
                {
                    GPSPoint gps_data = mavlink_receiver.getLatestGPSData();
                    mapping_system.processGPSData(gps_data);
                    no_data_counter = 0; // Reset timeout counter
                }
                else
                {
                    no_data_counter++;
                    if (no_data_counter >= MAX_NO_DATA_TIMEOUT)
                    {
                        cout << "GPS verisi alınamıyor. Bağlantıyı kontrol edin..." << endl;
                        no_data_counter = 0; // Reset to avoid spam
                    }
                }

                // Haritayı göster
                Mat map_img = mapping_system.getMapImage();
                imshow("GPS Haritalama Sistemi", map_img);

                // ESC tuşu kontrolü
                int key = waitKey(static_cast<int>(Constants::UPDATE_INTERVAL * 1000));
                if (key == 27)
                { // ESC
                    break;
                }

                // Bağlantı kontrolü
                if (!mavlink_receiver.isConnected())
                {
                    cerr << "MAVLink bağlantısı kesildi!" << endl;
                    break;
                }

                // Her 10 saniyede bir durum bilgisi
                static int counter = 0;
                if (++counter % 100 == 0)
                {
                    cout << "MAVLink sistemi çalışıyor... (" << counter / 10 << " saniye)" << endl;
                }
            }

            mavlink_receiver.disconnect();
        }

        // Programdan çıkarken rotayı kaydet
        mapping_system.exportRoute("current_route.csv");

        cout << "Sistem kapatılıyor..." << endl;
        destroyAllWindows();
    }
    catch (const exception &e)
    {
        cerr << "Hata: " << e.what() << endl;
        return -1;
    }

    return 0;
}
