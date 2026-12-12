// GraphAsset document layer: the text encode/decode pair, the file
// save/load pair wrapping them, the pure mutators and lookups, and the
// structural validate() gate from GraphAsset.h. Everything here is
// device-free; the only I/O is a temp file that the RAII guard removes.

#include "whale/audio/graph/GraphAsset.h"
#include "whale/audio/graph/GraphTypes.h"
#include "test_framework.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace whale;
using namespace whale::sgraph;

namespace {

// The one temp file a case touches. Removal also runs when a REQUIRE
// returns early, because the guard is destroyed on the way out.
struct TempGraphFile {
    std::filesystem::path path;

    explicit TempGraphFile(std::string filename) {
        path = std::filesystem::temp_directory_path() / std::move(filename);
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
    ~TempGraphFile() {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
    TempGraphFile(const TempGraphFile&) = delete;
    TempGraphFile& operator=(const TempGraphFile&) = delete;

    [[nodiscard]] std::string string() const { return path.string(); }
};

// A valid asset exercising every field encode() emits: parameters, node
// positions, node params, a sample URI, a target parameter, connections.
// Names carry characters quote() must escape so the round-trip proves them.
GraphAsset make_rich_asset() {
    GraphAsset asset;
    asset.name = "foot\"step\\tab\tnewline\nend";
    (void)asset.add_parameter(GraphAssetParameter{"surface", 1.5f, -1.0f, 3.0f, 0.0f});
    (void)asset.add_parameter(GraphAssetParameter{"level", 0.75f, 0.0f, 1.0f, 0.02f});
    (void)asset.add_node("my player", "sample_player");
    (void)asset.add_node("surface_get", "param_get");
    (void)asset.add_node("vca", "vca");
    (void)asset.add_node("out", "graph_out");
    GraphAssetNode* player = asset.find_node("my player");
    player->x = 12.5f;
    player->y = -3.25f;
    GraphAssetNode* getter = asset.find_node("surface_get");
    getter->x = -40.0f;
    getter->y = 0.125f;
    (void)asset.set_node_param("my player", "gain_db", -6.25f);
    (void)asset.set_node_param("my player", "pitch", 1.5f);
    (void)asset.set_node_param("my player", "loop", 1.0f);
    (void)asset.set_node_sample("my player", "assets/dry \"mix\"\\final.wav");
    (void)asset.set_node_param("surface_get", "scale", 2.5f);
    (void)asset.set_node_param("surface_get", "offset", -0.5f);
    (void)asset.set_node_target("surface_get", "surface");
    (void)asset.set_node_param("vca", "gain", 0.25f);
    (void)asset.add_connection("my player", "out", "vca", "in");
    (void)asset.add_connection("surface_get", "value", "vca", "gain");
    (void)asset.add_connection("vca", "out", "out", "in");
    return asset;
}

bool check_assets_equal(const GraphAsset& expected, const GraphAsset& actual) {
    bool ok = true;
    const auto expect = [&ok](bool condition) {
        if (!condition) {
            ok = false;
        }
    };
    expect(actual.name == expected.name);
    expect(actual.parameters.size() == expected.parameters.size());
    if (actual.parameters.size() == expected.parameters.size()) {
        for (usize index = 0; index < expected.parameters.size(); ++index) {
            const GraphAssetParameter& want = expected.parameters[index];
            const GraphAssetParameter& got = actual.parameters[index];
            expect(got.name == want.name);
            expect(got.default_value == want.default_value);
            expect(got.min_value == want.min_value);
            expect(got.max_value == want.max_value);
            expect(got.smoothing_seconds == want.smoothing_seconds);
        }
    }
    expect(actual.nodes.size() == expected.nodes.size());
    if (actual.nodes.size() == expected.nodes.size()) {
        for (usize index = 0; index < expected.nodes.size(); ++index) {
            const GraphAssetNode& want = expected.nodes[index];
            const GraphAssetNode& got = actual.nodes[index];
            expect(got.name == want.name);
            expect(got.type == want.type);
            expect(got.sample == want.sample);
            expect(got.target == want.target);
            expect(got.x == want.x);
            expect(got.y == want.y);
            expect(got.params.size() == want.params.size());
            if (got.params.size() == want.params.size()) {
                for (usize param = 0; param < want.params.size(); ++param) {
                    expect(got.params[param].first == want.params[param].first);
                    expect(got.params[param].second == want.params[param].second);
                }
            }
        }
    }
    expect(actual.connections.size() == expected.connections.size());
    if (actual.connections.size() == expected.connections.size()) {
        for (usize index = 0; index < expected.connections.size(); ++index) {
            const GraphAssetConnection& want = expected.connections[index];
            const GraphAssetConnection& got = actual.connections[index];
            expect(got.from_node == want.from_node);
            expect(got.from_port == want.from_port);
            expect(got.to_node == want.to_node);
            expect(got.to_port == want.to_port);
        }
    }
    if (!ok) {
        CHECK(ok);
    }
    return ok;
}

GraphAsset make_minimal_valid_asset() {
    GraphAsset asset;
    asset.name = "valid";
    (void)asset.add_node("dc1", "dc");
    (void)asset.add_node("out", "graph_out");
    (void)asset.add_connection("dc1", "out", "out", "in");
    return asset;
}

} // namespace

TEST_CASE(audio_graph_asset_save_load_file_roundtrip) {
    // A space in the file name proves save/load take the path verbatim.
    const TempGraphFile temp{"whale graph asset roundtrip.whalegraph"};
    const GraphAsset original = make_rich_asset();
    std::string error;
    REQUIRE(original.validate(&error));
    CHECK(error.empty());

    REQUIRE(save_graph_asset(temp.string(), original, &error));
    CHECK(error.empty());

    // The bytes on disk are exactly the documented text form.
    std::ifstream raw_stream(temp.path, std::ios::binary);
    REQUIRE(raw_stream.good());
    std::ostringstream raw;
    raw << raw_stream.rdbuf();
    CHECK(raw.str() == encode_graph_asset(original));

    GraphAsset loaded;
    REQUIRE(load_graph_asset(temp.string(), loaded, &error));
    CHECK(check_assets_equal(original, loaded));
    CHECK(encode_graph_asset(loaded) == encode_graph_asset(original));
    CHECK(loaded.validate(&error));

    // The error pointer is optional on both halves of the pair.
    CHECK(save_graph_asset(temp.string(), original));
    GraphAsset reloaded;
    CHECK(load_graph_asset(temp.string(), reloaded));
    CHECK(check_assets_equal(original, reloaded));
}

TEST_CASE(audio_graph_asset_encode_decode_roundtrip_fields_and_floats) {
    const GraphAsset original = make_rich_asset();
    const std::string encoded = encode_graph_asset(original);
    CHECK(encoded.rfind("whalegraph 1\n", 0) == 0);
    CHECK(encoded.find("end\n") == encoded.size() - 4);
    GraphAsset decoded;
    std::string error;
    REQUIRE(decode_graph_asset(encoded, decoded, &error));
    CHECK(check_assets_equal(original, decoded));
    CHECK(encode_graph_asset(decoded) == encoded);

    // The %.9g spelling must carry every finite f32 back bit-exactly enough
    // that a second encode is byte-identical, extremes included.
    const std::vector<f32> extremes = {0.1f,
                                       1.0f / 3.0f,
                                       -1234.5678f,
                                       1.0e-20f,
                                       std::numeric_limits<f32>::denorm_min(),
                                       std::numeric_limits<f32>::max(),
                                       -0.0f,
                                       220.5f};
    for (const f32 value : extremes) {
        GraphAsset asset;
        asset.name = "floats";
        (void)asset.add_node("dc1", "dc");
        (void)asset.set_node_param("dc1", "value", value);
        GraphAssetNode* node = asset.find_node("dc1");
        node->x = value;
        node->y = -value;
        const std::string text = encode_graph_asset(asset);
        GraphAsset round;
        REQUIRE(decode_graph_asset(text, round, &error));
        const GraphAssetNode* round_node = round.find_node("dc1");
        REQUIRE(round_node != nullptr);
        REQUIRE(round_node->params.size() == 1);
        CHECK(round_node->params[0].second == value);
        CHECK(round_node->x == value);
        CHECK(round_node->y == -value);
        CHECK(encode_graph_asset(round) == text);
    }

    // Legacy three-token node lines (no position), blank lines and comments
    // decode; re-encoding writes the current five-token form.
    const std::string legacy =
        "# leading comment\n"
        "\n"
        "whalegraph 1 # inline comment\n"
        "name \"legacy\" # trailing comment\n"
        "node \"dc\" \"dc\"\n"
        "node \"out\" \"graph_out\"\n"
        "connect \"dc\" \"out\" \"out\" \"in\"\n"
        "end\n";
    GraphAsset from_legacy;
    REQUIRE(decode_graph_asset(legacy, from_legacy, &error));
    CHECK(from_legacy.name == "legacy");
    const GraphAssetNode* dc_node = from_legacy.find_node("dc");
    REQUIRE(dc_node != nullptr);
    CHECK(dc_node->x == 0.0f);
    CHECK(dc_node->y == 0.0f);
    CHECK(encode_graph_asset(from_legacy).find("node \"dc\" \"dc\" 0 0\n") !=
          std::string::npos);
    CHECK(from_legacy.validate(&error));

    // An empty document still has the header/name/end skeleton.
    GraphAsset empty;
    GraphAsset empty_round;
    REQUIRE(decode_graph_asset(encode_graph_asset(empty), empty_round, &error));
    CHECK(empty_round.name.empty());
    CHECK(empty_round.nodes.empty());
}

TEST_CASE(audio_graph_asset_decode_rejects_malformed_documents) {
    struct BadDocument {
        const char* text;
        const char* needle;
    };
    const std::vector<BadDocument> bad_documents = {
        {"", "missing whalegraph header"},
        {"name \"x\"\nend\n", "missing whalegraph header"},
        {"whalegraph 2\nname \"x\"\nend\n", "unsupported graph version"},
        {"whalegraph\nend\n", "unsupported graph version"},
        {"whalegraph 1\ngarbage \"x\"\nend\n", "unknown command"},
        {"whalegraph 1\nname \"unterminated\nend\n", "malformed quoting"},
        {"whalegraph 1\nname \"a\\q\"\nend\n", "malformed quoting"},
        {"whalegraph 1\nnode \"only\"\nend\n", "bad node"},
        {"whalegraph 1\nnode_param \"ghost\" \"gain\" 1\nend\n", "references unknown node"},
        {"whalegraph 1\nnode_sample \"ghost\" \"a.wav\"\nend\n", "references unknown node"},
        {"whalegraph 1\nnode_target \"ghost\" \"level\"\nend\n", "references unknown node"},
        {"whalegraph 1\nnode \"d\" \"dc\"\nnode_param \"d\" \"value\" inf\nend\n",
         "bad node_param value"},
        {"whalegraph 1\nnode \"d\" \"dc\"\nnode_param \"d\" \"value\" 1x\nend\n",
         "bad node_param value"},
        {"whalegraph 1\nnode \"d\" \"dc\"\nnode_param \"d\" \"value\" nan\nend\n",
         "bad node_param value"},
        {"whalegraph 1\nparameter \"p\" 0 0 1 0.02\nparameter \"p\" 0 0 1 0.02\nend\n",
         "duplicate or invalid parameter"},
        {"whalegraph 1\nparameter \"p\" 0 2 1 0.02\nend\n", "duplicate or invalid parameter"},
        {"whalegraph 1\nparameter \"p\" 0 0 nope 0.02\nend\n", "bad parameter number"},
        {"whalegraph 1\nconnect \"a\" \"out\"\nend\n", "bad connect"},
        {"whalegraph 1\nname \"x\"\nend\nname \"late\"\n", "trailing data after end"},
    };
    for (const BadDocument& bad : bad_documents) {
        // decode parses aside and only publishes on success, so a rejected
        // document leaves the caller's asset exactly as it was.
        GraphAsset out;
        out.name = "sentinel";
        (void)out.add_node("keep", "dc");
        std::string error;
        CHECK(!decode_graph_asset(bad.text, out, &error));
        CHECK(error.find(bad.needle) != std::string::npos);
        CHECK(out.name == "sentinel");
        CHECK(out.nodes.size() == 1);
        CHECK(out.nodes[0].name == "keep");
        // And with no error sink at all it is still a clean false.
        CHECK(!decode_graph_asset(bad.text, out));
        CHECK(out.name == "sentinel");
    }
}

TEST_CASE(audio_graph_asset_save_load_errors_and_overwrite) {
    const TempGraphFile temp{"whale_graph_asset_overwrite.whalegraph"};
    const GraphAsset first = make_rich_asset();
    GraphAsset second = make_rich_asset();
    second.name = "second";
    (void)second.set_node_param("vca", "gain", 0.5f);
    std::string error;

    REQUIRE(save_graph_asset(temp.string(), first, &error));
    // Saving again truncates: the file is the second asset, byte for byte.
    REQUIRE(save_graph_asset(temp.string(), second, &error));
    GraphAsset loaded;
    REQUIRE(load_graph_asset(temp.string(), loaded, &error));
    CHECK(check_assets_equal(second, loaded));

    // A missing input file is a clean false that names the path.
    const std::filesystem::path missing =
        std::filesystem::temp_directory_path() / "whale_graph_asset_missing_9f3.whalegraph";
    {
        std::error_code ec;
        std::filesystem::remove(missing, ec);
    }
    GraphAsset untouched;
    untouched.name = "sentinel";
    CHECK(!load_graph_asset(missing.string(), untouched, &error));
    CHECK(error.find("cannot open") != std::string::npos);
    CHECK(error.find(missing.string()) != std::string::npos);
    CHECK(untouched.name == "sentinel");

    // So is an unwritable output: the parent directory does not exist.
    const std::filesystem::path parent =
        std::filesystem::temp_directory_path() / "whale_graph_asset_no_such_dir";
    {
        std::error_code ec;
        std::filesystem::remove_all(parent, ec);
    }
    const std::filesystem::path unwritable = parent / "asset.whalegraph";
    CHECK(!save_graph_asset(unwritable.string(), first, &error));
    CHECK(error.find("cannot open") != std::string::npos);
    CHECK(error.find(unwritable.string()) != std::string::npos);
    CHECK(!std::filesystem::exists(unwritable));
    CHECK(!save_graph_asset(unwritable.string(), first));

    // A malformed file on disk surfaces the decode error and keeps the
    // caller's asset untouched.
    const TempGraphFile bad_file{"whale_graph_asset_malformed.whalegraph"};
    {
        std::ofstream bad(bad_file.path, std::ios::binary | std::ios::trunc);
        REQUIRE(bad.good());
        bad << "not a graph\n";
    }
    CHECK(!load_graph_asset(bad_file.string(), untouched, &error));
    CHECK(error.find("missing whalegraph header") != std::string::npos);
    CHECK(untouched.name == "sentinel");
}

TEST_CASE(audio_graph_asset_mutators_lookup_and_capacity) {
    const f32 inf = std::numeric_limits<f32>::infinity();
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();

    GraphAsset asset;
    const GraphAsset& const_asset = asset;
    CHECK(const_asset.find_node("osc") == nullptr);
    CHECK(const_asset.find_parameter("level") == nullptr);
    CHECK(const_asset.node_index("osc") == kGraphInvalidIndex);

    // add_parameter: boundary values pass (min == max, zero smoothing snaps);
    // empty, duplicate, inverted range, negative smoothing and any
    // non-finite field are refused without growing the table.
    CHECK(asset.add_parameter(GraphAssetParameter{"level", 0.5f, 0.5f, 0.5f, 0.0f}));
    const GraphAssetParameter* level = asset.find_parameter("level");
    REQUIRE(level != nullptr);
    CHECK(level->default_value == 0.5f);
    CHECK(level->min_value == 0.5f);
    CHECK(level->max_value == 0.5f);
    CHECK(level->smoothing_seconds == 0.0f);
    CHECK(!asset.add_parameter(GraphAssetParameter{"", 0.0f, 0.0f, 1.0f, 0.0f}));
    CHECK(!asset.add_parameter(GraphAssetParameter{"level", 0.0f, 0.0f, 1.0f, 0.0f}));
    CHECK(!asset.add_parameter(GraphAssetParameter{"range", 0.0f, 2.0f, 1.0f, 0.0f}));
    CHECK(!asset.add_parameter(GraphAssetParameter{"smooth", 0.0f, 0.0f, 1.0f, -0.1f}));
    CHECK(!asset.add_parameter(GraphAssetParameter{"d", inf, 0.0f, 1.0f, 0.0f}));
    CHECK(!asset.add_parameter(GraphAssetParameter{"m", 0.0f, nan, 1.0f, 0.0f}));
    CHECK(!asset.add_parameter(GraphAssetParameter{"x", 0.0f, 0.0f, inf, 0.0f}));
    CHECK(!asset.add_parameter(GraphAssetParameter{"s", 0.0f, 0.0f, 1.0f, -inf}));
    CHECK(asset.parameters.size() == 1);

    // The parameter table stops at kGraphMaxParameters.
    GraphAsset full_params;
    for (u32 index = 0; index < kGraphMaxParameters; ++index) {
        CHECK(full_params.add_parameter(
            GraphAssetParameter{"p" + std::to_string(index), 0.0f, 0.0f, 1.0f, 0.02f}));
    }
    CHECK(!full_params.add_parameter(
        GraphAssetParameter{"overflow", 0.0f, 0.0f, 1.0f, 0.02f}));
    CHECK(full_params.parameters.size() == kGraphMaxParameters);

    // add_node returns the appended node; indices follow insertion order.
    GraphAssetNode& osc = asset.add_node("osc", "osc_sine");
    CHECK(osc.name == "osc");
    CHECK(osc.type == "osc_sine");
    CHECK(&osc == &asset.nodes.back());
    (void)asset.add_node("out", "graph_out");
    CHECK(asset.node_index("osc") == 0);
    CHECK(asset.node_index("out") == 1);
    CHECK(const_asset.node_index("missing") == kGraphInvalidIndex);
    CHECK(const_asset.find_node("osc") == &asset.nodes[0]);
    CHECK(asset.find_node("missing") == nullptr);

    // set_node_param: unknown nodes and non-finite values are refused;
    // re-setting a name replaces its value instead of appending a twin.
    CHECK(!asset.set_node_param("missing", "frequency", 440.0f));
    CHECK(asset.set_node_param("osc", "frequency", 440.0f));
    CHECK(asset.set_node_param("osc", "frequency", 220.0f));
    CHECK(!asset.set_node_param("osc", "frequency", inf));
    CHECK(!asset.set_node_param("osc", "frequency", nan));
    const GraphAssetNode* osc_node = const_asset.find_node("osc");
    REQUIRE(osc_node != nullptr);
    REQUIRE(osc_node->params.size() == 1);
    CHECK(osc_node->params[0].first == "frequency");
    CHECK(osc_node->params[0].second == 220.0f);
    // The non-const overload hands back the mutable node.
    GraphAssetNode* mutable_osc = asset.find_node("osc");
    REQUIRE(mutable_osc != nullptr);
    mutable_osc->x = 7.5f;
    CHECK(const_asset.find_node("osc")->x == 7.5f);

    // set_node_sample / set_node_target: unknown nodes refused, known
    // nodes take the new value (overwrite, including the latest write).
    CHECK(!asset.set_node_sample("missing", "a.wav"));
    CHECK(asset.set_node_sample("osc", "a.wav"));
    CHECK(asset.set_node_sample("osc", "b.wav"));
    CHECK(const_asset.find_node("osc")->sample == "b.wav");
    CHECK(!asset.set_node_target("missing", "level"));
    CHECK(asset.set_node_target("osc", "level"));
    CHECK(asset.set_node_target("osc", "surface"));
    CHECK(const_asset.find_node("osc")->target == "surface");

    // add_connection is a plain append bounded by kGraphMaxEdges; it does
    // not resolve node names (validate() owns that check).
    GraphAsset edges;
    for (u32 index = 0; index < kGraphMaxEdges; ++index) {
        CHECK(edges.add_connection("a", "out", "b", "in"));
    }
    CHECK(!edges.add_connection("a", "out", "b", "in"));
    CHECK(edges.connections.size() == kGraphMaxEdges);
    CHECK(edges.connections.front().from_node == "a");
    CHECK(edges.connections.back().to_port == "in");
}

TEST_CASE(audio_graph_asset_validate_structural_gate) {
    const auto expect_invalid = [](const GraphAsset& graph, const char* needle) {
        std::string error;
        CHECK(!graph.validate(&error));
        if (error.find(needle) == std::string::npos) {
            std::printf("      validate error='%s' (wanted substring '%s')\n", error.c_str(),
                        needle);
        }
        CHECK(error.find(needle) != std::string::npos);
        // The nullptr form is the same gate without the message.
        CHECK(!graph.validate());
    };

    const GraphAsset valid = make_minimal_valid_asset();
    std::string error;
    CHECK(valid.validate(&error));
    CHECK(error.empty());
    CHECK(valid.validate());

    {
        GraphAsset graph = make_minimal_valid_asset();
        graph.name.clear();
        expect_invalid(graph, "graph name is empty");
    }
    {
        GraphAsset graph;
        graph.name = "x";
        expect_invalid(graph, "graph has no nodes");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.add_node("", "dc");
        expect_invalid(graph, "has an empty name");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.add_node("dc1", "dc");
        expect_invalid(graph, "duplicate node name 'dc1'");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.add_node("mystery", "no_such_type");
        expect_invalid(graph, "unknown node type 'no_such_type'");
    }
    {
        GraphAsset graph;
        graph.name = "x";
        (void)graph.add_node("dc1", "dc");
        expect_invalid(graph, "exactly one graph_out");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.add_node("out2", "graph_out");
        expect_invalid(graph, "exactly one graph_out");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.add_node("osc", "osc_sine");
        (void)graph.set_node_sample("osc", "x.wav");
        expect_invalid(graph, "has a sample but its type does not use one");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.set_node_target("dc1", "level");
        expect_invalid(graph, "has a target but its type does not use one");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.add_node("get", "param_get");
        expect_invalid(graph, "requires a target parameter");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.add_node("get", "param_get");
        (void)graph.set_node_target("get", "nope");
        expect_invalid(graph, "targets unknown parameter 'nope'");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.add_node("osc", "osc_sine");
        (void)graph.set_node_param("osc", "bogus", 1.0f);
        expect_invalid(graph, "has unknown parameter 'bogus'");
    }
    {
        // Bypass the setter so a non-finite value reaches the node table;
        // validate re-checks finiteness instead of trusting the mutator.
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.add_node("osc", "osc_sine");
        graph.find_node("osc")->params.emplace_back(
            "frequency", std::numeric_limits<f32>::infinity());
        expect_invalid(graph, "is not finite");
    }
    {
        // Likewise a hand-pushed parameter table skips add_parameter's
        // gate, and validate applies the same range rules itself.
        GraphAsset graph = make_minimal_valid_asset();
        graph.parameters.push_back(GraphAssetParameter{"bad", 0.0f, 2.0f, 1.0f, 0.02f});
        expect_invalid(graph, "has an invalid range");
        CHECK(graph.validate(&error) == false);
        CHECK(error.find("parameter 'bad'") != std::string::npos);
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        graph.parameters.push_back(
            GraphAssetParameter{"inf_range", std::numeric_limits<f32>::infinity(), 0.0f, 1.0f, 0.0f});
        expect_invalid(graph, "parameter 'inf_range' has an invalid range");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        graph.parameters.push_back(GraphAssetParameter{"", 0.0f, 0.0f, 1.0f, 0.0f});
        expect_invalid(graph, "parameter name is empty");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        graph.parameters.push_back(GraphAssetParameter{"dup", 0.0f, 0.0f, 1.0f, 0.0f});
        graph.parameters.push_back(GraphAssetParameter{"dup", 0.0f, 0.0f, 1.0f, 0.0f});
        expect_invalid(graph, "duplicate parameter name 'dup'");
    }
    {
        // Connections cleared first: the single-source scan would otherwise
        // report the duplicate destination before reaching this connection.
        GraphAsset graph = make_minimal_valid_asset();
        graph.connections.clear();
        (void)graph.add_connection("ghost", "out", "out", "in");
        expect_invalid(graph, "connection references an unknown node");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        graph.connections.clear();
        (void)graph.add_connection("dc1", "bogus", "out", "in");
        expect_invalid(graph, "unknown output port 'bogus'");
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        graph.connections.clear();
        (void)graph.add_connection("dc1", "out", "out", "bogus");
        expect_invalid(graph, "unknown input port 'bogus'");
    }
    {
        // Audio into a control port: the message names both port kinds.
        GraphAsset graph;
        graph.name = "mismatch";
        (void)graph.add_node("osc", "osc_sine");
        (void)graph.add_node("gain", "gain");
        (void)graph.add_node("out", "graph_out");
        (void)graph.add_connection("osc", "out", "gain", "gain");
        (void)graph.add_connection("gain", "out", "out", "in");
        std::string mismatch_error;
        CHECK(!graph.validate(&mismatch_error));
        CHECK(mismatch_error.find("port type mismatch") != std::string::npos);
        CHECK(mismatch_error.find("(audio)") != std::string::npos);
        CHECK(mismatch_error.find("(control)") != std::string::npos);
    }
    {
        GraphAsset graph = make_minimal_valid_asset();
        (void)graph.add_node("osc", "osc_sine");
        (void)graph.add_connection("osc", "out", "out", "in");
        expect_invalid(graph, "has multiple sources");
    }
    {
        // The rich fixture (sample + target + parameters + valid ports)
        // passes the same gate.
        const GraphAsset rich = make_rich_asset();
        CHECK(rich.validate(&error));
    }
}

TEST_CASE(audio_graph_types_pure_helpers_and_rng) {
    // The names validate() prints for a port-type mismatch.
    CHECK(std::string(graph_port_type_name(GraphPortType::Audio)) == "audio");
    CHECK(std::string(graph_port_type_name(GraphPortType::Control)) == "control");
    CHECK(std::string(graph_port_type_name(GraphPortType::Trigger)) == "trigger");
    CHECK(std::string(graph_port_type_name(static_cast<GraphPortType>(99))) == "unknown");

    // graph_sanitize: finite values pass through untouched, denormal-tiny
    // magnitudes and every non-finite value collapse to zero.
    CHECK(graph_sanitize(1.5f) == 1.5f);
    CHECK(graph_sanitize(-2.5f) == -2.5f);
    CHECK(graph_sanitize(0.0f) == 0.0f);
    CHECK(graph_sanitize(1.0e-19f) == 1.0e-19f);
    CHECK(graph_sanitize(1.0e-21f) == 0.0f);
    CHECK(graph_sanitize(-1.0e-21f) == 0.0f);
    CHECK(graph_sanitize(std::numeric_limits<f32>::infinity()) == 0.0f);
    CHECK(graph_sanitize(-std::numeric_limits<f32>::infinity()) == 0.0f);
    CHECK(graph_sanitize(std::numeric_limits<f32>::quiet_NaN()) == 0.0f);

    // graph_clamp_finite: ordinary clamping, non-finite falls back to the
    // low bound, and an inverted range yields the low bound as well.
    CHECK(graph_clamp_finite(0.5f, 0.0f, 1.0f) == 0.5f);
    CHECK(graph_clamp_finite(-1.0f, 0.0f, 1.0f) == 0.0f);
    CHECK(graph_clamp_finite(2.0f, 0.0f, 1.0f) == 1.0f);
    CHECK(graph_clamp_finite(std::numeric_limits<f32>::quiet_NaN(), 0.25f, 1.0f) == 0.25f);
    CHECK(graph_clamp_finite(std::numeric_limits<f32>::infinity(), 0.25f, 1.0f) == 0.25f);
    CHECK(graph_clamp_finite(-std::numeric_limits<f32>::infinity(), 0.25f, 1.0f) == 0.25f);
    CHECK(graph_clamp_finite(0.5f, 2.0f, 1.0f) == 2.0f);

    // GraphRng: equal seeds replay the same sequence, reset() replays it
    // again, every next_unit() lands in [-1, 1), and seed 0 is remapped to
    // the documented default state instead of a stuck zero generator.
    GraphRng first(42);
    GraphRng second(42);
    for (u32 index = 0; index < 1024; ++index) {
        const f32 a = first.next_unit();
        const f32 b = second.next_unit();
        CHECK(a == b);
        CHECK(a >= -1.0f && a < 1.0f);
    }
    CHECK(first.state() == second.state());
    first.reset(42);
    GraphRng fresh(42);
    CHECK(first.next_u64() == fresh.next_u64());
    CHECK(first.next_unit() == fresh.next_unit());

    GraphRng zero(0);
    GraphRng fallback;
    CHECK(zero.state() == 0x9E3779B97F4A7C15ull);
    CHECK(zero.state() == fallback.state());
    CHECK(zero.next_u64() == fallback.next_u64());
}
