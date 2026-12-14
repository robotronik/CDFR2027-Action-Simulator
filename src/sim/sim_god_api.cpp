/*
 * God-mode HTTP server.
 *
 * A separate loopback-only Crow app so the imported robot API stays untouched.
 * The page moves the opponent and game elements and presses the Arduino
 * sensors; writes are queued for the main loop by sim_god.cpp.
 */
#include "sim/sim_god_api.h"

#include <fstream>
#include <sstream>
#include <string>

#include <crow.h>

#include "Robot.hpp"
#include "defs/constante.h"
#include "sim/sim_arduino.h"
#include "sim/sim_drive.h"
#include "sim/sim_god.h"
#include "utils/json.hpp"
#include "utils/logger.hpp"

using json = nlohmann::json;

#define SIM_GOD_LOOSE_COUNT 4

static crow::SimpleApp g_app;
static Robot* g_robot = nullptr;


static crow::response jsonResponse(const json& body, int code = 200) {
    crow::response res(code, body.dump());
    res.set_header("Content-Type", "application/json");
    return res;
}

static crow::response errorResponse(const char* message, int code) {
    return jsonResponse(json{{"error", message}}, code);
}

static bool parseBody(const crow::request& req, json& out) {
    out = json::parse(req.body, nullptr, false);
    return !out.is_discarded() && out.is_object();
}

static bool pushCmd(int type, int index, int value, double x, double y, double a) {
    const sim_god_cmd cmd = {type, index, value, x, y, a};
    return sim_god_push(cmd);
}

static crow::response godState() {
    position_t pose = {0.0, 0.0, 0.0};
    sim_drive_pose(&pose.x, &pose.y, &pose.a);

    const position_t& opp = g_robot->table.opponentPos;
    json j;
    j["mode"] = sim_god_mode();
    j["pose"] = {{"x", pose.x}, {"y", pose.y}, {"a", pose.a}};
    j["opponent"] = {{"x", opp.x}, {"y", opp.y}, {"a", opp.a}};

    json sensors = json::array();
    for (int i = 0; i < SIM_SENSOR_COUNT; ++i)
        sensors.push_back(sim_arduino_sensor(i));
    j["sensors"] = sensors;

    json quarry = json::array();
    for (int i = 0; i < QUARRY_ZONE_COUNT; ++i)
        quarry.push_back(g_robot->table.quarry[i].stone_count);
    j["quarry"] = quarry;

    json loose = json::array();
    for (int i = 0; i < SIM_GOD_LOOSE_COUNT; ++i) {
        const quarry_t& s = g_robot->table.looseStones[i];
        loose.push_back({{"x", s.pos.x}, {"y", s.pos.y}, {"a", s.pos.a}, {"nb", s.stone_count}});
    }
    j["loose"] = loose;

    json wall = json::array();
    for (int i = 0; i < WALL_ZONE_COUNT; ++i)
        wall.push_back(g_robot->table.wallZone[i].stone_count);
    j["wall"] = wall;

    json tower = json::array();
    for (int i = 0; i < TOWER_ZONE_COUNT; ++i)
        tower.push_back(g_robot->table.towerZone[i].stone_count);
    j["tower"] = tower;
    return jsonResponse(j);
}

static crow::response setZone(const crow::request& req, bool tower) {
    json body;
    if (!parseBody(req, body) || !body.contains("id") || !body.contains("count"))
        return errorResponse("invalid request", 400);
    const int id = body["id"].get<int>();
    const int count = body["count"].get<int>();
    const int max = tower ? TOWER_ZONE_COUNT : WALL_ZONE_COUNT;
    if (id < 0 || id >= max)
        return errorResponse("invalid zone", 400);
    if (!pushCmd(tower ? SIM_GOD_TOWER : SIM_GOD_WALL, id, count, 0.0, 0.0, 0.0))
        return errorResponse("queue full", 503);
    return jsonResponse(json{{"ok", true}});
}

static const char* mimeType(const std::string& ext) {
    if (ext == "svg") return "image/svg+xml";
    if (ext == "png") return "image/png";
    if (ext == "ico") return "image/x-icon";
    if (ext == "html") return "text/html; charset=utf-8";
    return "application/octet-stream";
}

static crow::response serveFile(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file)
        return errorResponse("not found", 404);
    std::stringstream buffer;
    buffer << file.rdbuf();
    const std::string ext = path.substr(path.find_last_of('.') + 1);
    crow::response res(200, buffer.str());
    res.set_header("Content-Type", mimeType(ext));
    return res;
}

static crow::response godGlobal() {
    Robot& robot = *g_robot;
    json response;
    response["status"] = static_cast<int>(robot.state());
    response["robot"] = robot;
    response["table"] = robot.table;

    json lidar = json::array();
    for (int i = 0; i < robot.sensor.lidar.count; ++i)
        lidar.push_back({{"x", robot.sensor.lidar.data[i].x}, {"y", robot.sensor.lidar.data[i].y}});
    response["lidar"] = lidar;

    json navigation;
    robot.navigation.pathJson(navigation);
    response["navigation"] = navigation;
    response["target_pos"] = (position_t)robot.drive.target;
    response["pos"] = (position_t)robot.drive.position;

    json pathfinding;
    to_json(pathfinding, robot.pathfind);
    response["pathfinding"] = pathfinding;
    return jsonResponse(response);
}

static void registerRoutes() {
    CROW_ROUTE(g_app, "/")([]() { return serveFile(SIM_GOD_HTML_PATH); });
    CROW_ROUTE(g_app, "/god")([]() { return serveFile(SIM_GOD_HTML_PATH); });
    CROW_ROUTE(g_app, "/assets/<string>")([](const std::string& name) {
        if (name.find("..") != std::string::npos || name.find('/') != std::string::npos)
            return errorResponse("invalid asset", 400);
        return serveFile(std::string(SIM_GOD_HTML_ROOT) + "/assets/" + name);
    });

    CROW_ROUTE(g_app, "/god/state")([]() { return godState(); });
    CROW_ROUTE(g_app, "/god/global")([]() { return godGlobal(); });

    CROW_ROUTE(g_app, "/god/start").methods(crow::HTTPMethod::POST)([]() {
        sim_god_set_mode(SIM_GOD_RUN);
        return jsonResponse(json{{"ok", true}});
    });
    CROW_ROUTE(g_app, "/god/pause").methods(crow::HTTPMethod::POST)([]() {
        sim_god_set_mode(SIM_GOD_PAUSE);
        return jsonResponse(json{{"ok", true}});
    });
    CROW_ROUTE(g_app, "/god/stop").methods(crow::HTTPMethod::POST)([]() {
        sim_god_set_mode(SIM_GOD_STOP);
        return jsonResponse(json{{"ok", true}});
    });

    CROW_ROUTE(g_app, "/god/opponent").methods(crow::HTTPMethod::POST)([](const crow::request& req) {
        json body;
        if (!parseBody(req, body))
            return errorResponse("invalid JSON", 400);
        const position_t cur = g_robot->table.opponentPos;
        const double x = body.contains("x") ? body["x"].get<double>() : cur.x;
        const double y = body.contains("y") ? body["y"].get<double>() : cur.y;
        const double a = body.contains("a") ? body["a"].get<double>() : cur.a;
        if (!pushCmd(SIM_GOD_OPPONENT, 0, 0, x, y, a))
            return errorResponse("queue full", 503);
        return jsonResponse(json{{"ok", true}});
    });

    CROW_ROUTE(g_app, "/god/sensor").methods(crow::HTTPMethod::POST)([](const crow::request& req) {
        json body;
        if (!parseBody(req, body) || !body.contains("id") || !body.contains("value"))
            return errorResponse("invalid request", 400);
        const int id = body["id"].get<int>();
        if (id < 0 || id >= SIM_SENSOR_COUNT)
            return errorResponse("invalid sensor", 400);
        if (!pushCmd(SIM_GOD_SENSOR, id, body["value"].get<bool>() ? 1 : 0, 0.0, 0.0, 0.0))
            return errorResponse("queue full", 503);
        return jsonResponse(json{{"ok", true}});
    });

    CROW_ROUTE(g_app, "/god/quarry").methods(crow::HTTPMethod::POST)([](const crow::request& req) {
        json body;
        if (!parseBody(req, body) || !body.contains("id"))
            return errorResponse("invalid request", 400);
        const int id = body["id"].get<int>();
        if (id < 0 || id >= QUARRY_ZONE_COUNT)
            return errorResponse("invalid quarry", 400);
        bool touched = false;
        if (body.contains("count")) {
            if (!pushCmd(SIM_GOD_QUARRY, id, body["count"].get<int>(), 0.0, 0.0, 0.0))
                return errorResponse("queue full", 503);
            touched = true;
        }
        if (body.contains("x") || body.contains("y") || body.contains("a")) {
            const position_t cur = g_robot->table.quarry[id].pos;
            const double x = body.contains("x") ? body["x"].get<double>() : cur.x;
            const double y = body.contains("y") ? body["y"].get<double>() : cur.y;
            const double a = body.contains("a") ? body["a"].get<double>() : cur.a;
            if (!pushCmd(SIM_GOD_QUARRY_POS, id, 0, x, y, a))
                return errorResponse("queue full", 503);
            touched = true;
        }
        if (!touched)
            return errorResponse("invalid request", 400);
        return jsonResponse(json{{"ok", true}});
    });

    CROW_ROUTE(g_app, "/god/loose").methods(crow::HTTPMethod::POST)([](const crow::request& req) {
        json body;
        if (!parseBody(req, body) || !body.contains("id"))
            return errorResponse("invalid request", 400);
        const int id = body["id"].get<int>();
        if (id < 0 || id >= SIM_GOD_LOOSE_COUNT)
            return errorResponse("invalid loose stone", 400);
        const quarry_t& cur = g_robot->table.looseStones[id];
        const double x = body.contains("x") ? body["x"].get<double>() : cur.pos.x;
        const double y = body.contains("y") ? body["y"].get<double>() : cur.pos.y;
        const double a = body.contains("a") ? body["a"].get<double>() : cur.pos.a;
        const int count = body.contains("count") ? body["count"].get<int>() : cur.stone_count;
        if (!pushCmd(SIM_GOD_LOOSE, id, count, x, y, a))
            return errorResponse("queue full", 503);
        return jsonResponse(json{{"ok", true}});
    });

    CROW_ROUTE(g_app, "/god/wall").methods(crow::HTTPMethod::POST)([](const crow::request& req) {
        return setZone(req, false);
    });

    CROW_ROUTE(g_app, "/god/tower").methods(crow::HTTPMethod::POST)([](const crow::request& req) {
        return setZone(req, true);
    });
}

void sim_god_api_start(Robot* robot) {
    g_robot = robot;
    registerRoutes();
    g_app.loglevel(crow::LogLevel::Warning);
    g_app.signal_clear().bindaddr("127.0.0.1").port(SIM_GOD_PORT).concurrency(2).run();
}

void sim_god_api_stop() {
    g_app.stop();
}
