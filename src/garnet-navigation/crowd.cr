require "./navmesh"

module Garnet::Navigation
  # One steering agent managed by `Crowd`.
  class CrowdAgent
    getter id : Int32
    property position : Vec3
    property velocity : Vec3 = Vec3.new
    property radius : Float32
    property max_speed : Float32
    property max_accel : Float32
    getter target : Vec3? = nil
    getter path = [] of Vec3
    property waypoint_index : Int32 = 0
    property path_revision : UInt64 = 0_u64

    def initialize(@id : Int32, @position : Vec3, *, @radius : Float32 = 0.4_f32,
                   @max_speed : Float32 = 4.0_f32, @max_accel : Float32 = 12.0_f32)
    end

    def set_path(target : Vec3, waypoints : Array(Vec3), revision : UInt64) : Nil
      @target = target
      @path = waypoints
      @waypoint_index = waypoints.size > 1 ? 1 : 0
      @path_revision = revision
    end

    def clear_target : Nil
      @target = nil
      @path.clear
      @waypoint_index = 0
    end

    def reached_target?(tolerance : Float32 = 0.35_f32) : Bool
      dest = @target || return true
      dx, dz = dest.x - @position.x, dest.z - @position.z
      ::Math.hypot(dx.to_f64, dz.to_f64) <= tolerance
    end
  end

  # Multi-agent navigation crowd with path following, automatic dynamic-obstacle
  # replanning, and pairwise local collision avoidance.
  class Crowd
    getter navmesh : NavMesh
    getter agents = {} of Int32 => CrowdAgent
    @next_id = 0

    def initialize(@navmesh : NavMesh)
    end

    def add_agent(position : Vec3, *, radius : Float32 = 0.4_f32,
                  max_speed : Float32 = 4.0_f32, max_accel : Float32 = 12.0_f32) : CrowdAgent
      @next_id += 1
      agent = CrowdAgent.new(@next_id, position, radius: radius, max_speed: max_speed, max_accel: max_accel)
      @agents[@next_id] = agent
      agent
    end

    def remove_agent(id : Int32) : Bool
      !@agents.delete(id).nil?
    end

    def set_target(agent : CrowdAgent, target : Vec3, *,
                   area_costs : Hash(Int32, Float32) = {} of Int32 => Float32) : Bool
      if waypoints = @navmesh.find_path(agent.position, target, area_costs: area_costs)
        agent.set_path(target, waypoints, @navmesh.obstacle_revision)
        true
      else
        agent.clear_target
        false
      end
    end

    # Advances every agent by *dt* seconds with path following and local avoidance.
    def step(dt : Float32) : Nil
      return if dt <= 0_f32
      replan_stale_agents

      desired = {} of Int32 => Vec3
      @agents.each do |id, agent|
        desired[id] = compute_desired_velocity(agent)
      end

      @agents.each do |id, agent|
        steer = apply_avoidance(agent, desired[id])
        dv = steer - agent.velocity
        max_dv = agent.max_accel * dt
        if dv.length > max_dv
          dv = dv * (max_dv / dv.length)
        end
        agent.velocity = agent.velocity + dv
        next_pos = agent.position + agent.velocity * dt
        if cell = @navmesh.cell_at(next_pos)
          if @navmesh.walkable_cell?(cell[0], cell[1])
            ground_y = @navmesh.heights[cell[1] * @navmesh.cols + cell[0]] || next_pos.y
            agent.position = Vec3.new(next_pos.x, ground_y, next_pos.z)
          else
            agent.velocity = Vec3.new
          end
        end
      end
    end

    private def replan_stale_agents : Nil
      rev = @navmesh.obstacle_revision
      @agents.each_value do |agent|
        if (target = agent.target) && agent.path_revision != rev
          set_target(agent, target)
        end
      end
    end

    private def compute_desired_velocity(agent : CrowdAgent) : Vec3
      return Vec3.new if agent.path.empty?
      while agent.waypoint_index < agent.path.size
        wp = agent.path[agent.waypoint_index]
        dx, dz = wp.x - agent.position.x, wp.z - agent.position.z
        dist = ::Math.hypot(dx.to_f64, dz.to_f64).to_f32
        if dist <= agent.radius * 0.6_f32
          agent.waypoint_index += 1
        else
          speed = agent.waypoint_index == agent.path.size - 1 ? {agent.max_speed, dist * 4_f32}.min : agent.max_speed
          return Vec3.new(dx / dist * speed, 0_f32, dz / dist * speed)
        end
      end
      Vec3.new
    end

    private def apply_avoidance(agent : CrowdAgent, preferred : Vec3) : Vec3
      avoid_x = 0_f32
      avoid_z = 0_f32
      @agents.each_value do |other|
        next if other.id == agent.id
        dx = agent.position.x - other.position.x
        dz = agent.position.z - other.position.z
        dist = ::Math.hypot(dx.to_f64, dz.to_f64).to_f32
        min_sep = agent.radius + other.radius + 0.25_f32
        next if dist >= min_sep
        if dist < 1e-4_f32
          avoid_x += agent.id.odd? ? 1_f32 : -1_f32
        else
          strength = ((min_sep - dist) / min_sep) * agent.max_speed * 2.5_f32
          # Add a small tangential bias so head-on agents slip smoothly past each other.
          nx, nz = dx / dist, dz / dist
          avoid_x += (nx - nz * 0.35_f32) * strength
          avoid_z += (nz + nx * 0.35_f32) * strength
        end
      end

      vx = preferred.x + avoid_x
      vz = preferred.z + avoid_z
      speed = ::Math.hypot(vx.to_f64, vz.to_f64).to_f32
      if speed > agent.max_speed
        scale = agent.max_speed / speed
        Vec3.new(vx * scale, 0_f32, vz * scale)
      else
        Vec3.new(vx, 0_f32, vz)
      end
    end
  end
end
