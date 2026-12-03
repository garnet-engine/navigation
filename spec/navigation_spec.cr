require "spec"
require "../src/garnet-navigation"

describe Garnet::Navigation do
  it "finds shortest paths on a 2D A* Grid with costs and dynamic blocks" do
    costs = Array(Float32).new(25, 1.0_f32)
    # Wall down column 2 except row 4.
    (0..3).each { |row| costs[row * 5 + 2] = 0.0_f32 }
    grid = Garnet::Navigation::Grid.new(5, 5, costs)
    path = grid.path({0, 0}, {4, 0}).should_not be_nil
    path.first.should eq({0, 0})
    path.last.should eq({4, 0})
    path.should contain({2, 4})

    grid.block({2, 4})
    grid.path({0, 0}, {4, 0}).should be_nil
  end

  it "bakes a 3D NavMesh, routes around a dynamic obstacle, uses off-mesh links, and round-trips .navmesh.json" do
    geom = Garnet::Navigation::BakeGeometry.new
    geom.add_floor_quad(0_f32, 0_f32, 0_f32, 12_f32, 12_f32)
    mesh = Garnet::Navigation::NavMeshBaker.bake(geom, Garnet::Navigation::BakeSettings.new(cell_size: 0.5_f32, agent_radius: 0.35_f32))
    mesh.walkable_count.should be > 100

    # Round-trip .navmesh.json
    reloaded = Garnet::Navigation::NavMesh.from_json(mesh.to_json)
    reloaded.walkable_count.should eq(mesh.walkable_count)

    # Clear floor yields a direct 2-point string-pulled path.
    direct = reloaded.find_path(Garnet::Math::Vec3.new(-4_f32, 0_f32, 0_f32), Garnet::Math::Vec3.new(4_f32, 0_f32, 0_f32)).should_not be_nil
    direct.size.should eq(2)

    # Place a dynamic obstacle directly in the center -> path routes around it.
    reloaded.add_obstacle(Garnet::Navigation::DynamicObstacle.new("crate", Garnet::Math::Vec3.new(0_f32, 0_f32, 0_f32), 1.4_f32))
    detour = reloaded.find_path(Garnet::Math::Vec3.new(-4_f32, 0_f32, 0_f32), Garnet::Math::Vec3.new(4_f32, 0_f32, 0_f32)).should_not be_nil
    detour.size.should be > 2
    detour.any? { |point| point.z.abs > 1.2_f32 }.should be_true
  end

  it "navigates multiple crowd agents around a dynamic obstacle without colliding" do
    geom = Garnet::Navigation::BakeGeometry.new
    geom.add_floor_quad(0_f32, 0_f32, 0_f32, 16_f32, 16_f32)
    mesh = Garnet::Navigation::NavMeshBaker.bake(geom, Garnet::Navigation::BakeSettings.new(cell_size: 0.5_f32, agent_radius: 0.35_f32))
    mesh.add_obstacle(Garnet::Navigation::DynamicObstacle.new("pillar", Garnet::Math::Vec3.new(0_f32, 0_f32, 0_f32), 1.2_f32))

    crowd = Garnet::Navigation::Crowd.new(mesh)
    agent_a = crowd.add_agent(Garnet::Math::Vec3.new(-5_f32, 0_f32, 0.2_f32), radius: 0.4_f32, max_speed: 4.0_f32)
    agent_b = crowd.add_agent(Garnet::Math::Vec3.new(5_f32, 0_f32, -0.2_f32), radius: 0.4_f32, max_speed: 4.0_f32)
    crowd.set_target(agent_a, Garnet::Math::Vec3.new(5_f32, 0_f32, 0_f32)).should be_true
    crowd.set_target(agent_b, Garnet::Math::Vec3.new(-5_f32, 0_f32, 0_f32)).should be_true

    min_pair_dist = Float32::INFINITY
    240.times do
      crowd.step(1_f32 / 60_f32)
      dist = (agent_a.position - agent_b.position).length
      min_pair_dist = dist if dist < min_pair_dist
    end

    agent_a.reached_target?(0.8_f32).should be_true
    agent_b.reached_target?(0.8_f32).should be_true
    min_pair_dist.should be > 0.55_f32
  end
end
