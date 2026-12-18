/* Simulator-only REST routes.
 *
 * The imported robot API has no endpoint that exposes every stone with its
 * StoneObject fields (stacking level, edge orientation, carried state). This
 * route serves the snapshot kept by sim_stones.cpp in that exact shape. */
#include "sim/sim_api_extra.h"

#include <vector>

#include "sim/sim_god.h"
#include "sim/sim_stones.h"
#include "utils/json.hpp"

using json = nlohmann::json;

static crow::response jsonResponse(const json& body) {
    crow::response res(body.dump());
    res.set_header("Content-Type", "application/json");
    return res;
}

static crow::response jsonOk() {
    return jsonResponse(json{{"ok", true}});
}

void sim_register_stone_routes(crow::SimpleApp& app, Robot& robot) {
    (void)robot;

    CROW_ROUTE(app, "/stones")([]() {
        const std::vector<StoneObject> stones = sim_stones_snapshot();
        json array = json::array();
        for (const StoneObject& stone : stones) {
            array.push_back({{"x", stone.pos.x},
                             {"y", stone.pos.y},
                             {"a", stone.pos.a},
                             {"heightLevel", stone.heightLevel},
                             {"vertical", stone.vertical},
                             {"carrying", stone.carrying}});
        }
        json response;
        response["stones"] = array;
        return jsonResponse(response);
    });

    CROW_ROUTE(app, "/sim/state")([]() {
        return jsonResponse(json{{"mode", sim_god_mode()}});
    });

    CROW_ROUTE(app, "/sim/start").methods(crow::HTTPMethod::POST)([]() {
        sim_god_set_mode(SIM_GOD_RUN);
        sim_god_request_start();
        return jsonOk();
    });

    CROW_ROUTE(app, "/sim/pause").methods(crow::HTTPMethod::POST)([]() {
        sim_god_set_mode(SIM_GOD_PAUSE);
        return jsonOk();
    });

    CROW_ROUTE(app, "/sim/stop").methods(crow::HTTPMethod::POST)([]() {
        sim_god_set_mode(SIM_GOD_STOP);
        return jsonOk();
    });
}
