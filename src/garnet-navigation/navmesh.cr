require "json"
require "garnet-math"
require "./grid"

module Garnet::Navigation
  alias Vec3 = Garnet::Math::Vec3

  # Input triangle soup for `NavMeshBaker.bake`.
  struct BakeGeometry
    getter vertices : Array(Vec3)
    getter indices : Array(Int32)

    def initialize(@vertices = [] of Vec3, @indices = [] of Int32)
      raise ArgumentError.new("NavMesh indices must be a multiple of 3") unless @indices.size % 3 == 0
    end

    # Appends a flat horizontal walkable quad centered at (*cx*, *y*, *cz*).
    def add_floor_quad(cx : Float32, y : Float32, cz : Float32, width : Float32, depth : Float32) : self
      base = @vertices.size
      hw, hd = width * 0.5_f32, depth * 0.5_f32
      @vertices << Vec3.new(cx - hw, y, cz - hd)
      @vertices << Vec3.new(cx + hw, y, cz - hd)
      @vertices << Vec3.new(cx + hw, y, cz + hd)
      @vertices << Vec3.new(cx - hw, y, cz + hd)
      @indices.concat([base, base + 2, base + 1, base, base + 3, base + 2])
      self
    end

    # Appends an axis-aligned box (top face is walkable if flat; vertical walls block).
    def add_box(min : Vec3, max : Vec3) : self
      base = @vertices.size
      @vertices << Vec3.new(min.x, min.y, min.z) << Vec3.new(max.x, min.y, min.z)
      @vertices << Vec3.new(max.x, max.y, min.z) << Vec3.new(min.x, max.y, min.z)
      @vertices << Vec3.new(min.x, min.y, max.z) << Vec3.new(max.x, min.y, max.z)
      @vertices << Vec3.new(max.x, max.y, max.z) << Vec3.new(min.x, max.y, max.z)
      faces = [
        {3, 7, 6, 2}, # +Y top
        {0, 1, 2, 3}, # -Z
        {5, 4, 7, 6}, # +Z
        {4, 0, 3, 7}, # -X
        {1, 5, 6, 2}, # +X
      ]
      faces.each do |quad|
        @indices.concat([base + quad[0], base + quad[1], base + quad[2], base + quad[0], base + quad[2], base + quad[3]])
      end
      self
    end
  end

  # Voxel heightfield bake parameters for `NavMeshBaker`.
  record BakeSettings,
    cell_size : Float32 = 0.5_f32,
    agent_height : Float32 = 1.8_f32,
    agent_radius : Float32 = 0.35_f32,
    max_slope_degrees : Float32 = 45.0_f32,
    max_climb : Float32 = 0.5_f32 do
    def validate : Nil
      raise ArgumentError.new("cell_size must be > 0") unless cell_size > 0_f32
      raise ArgumentError.new("agent_height must be > 0") unless agent_height > 0_f32
      raise ArgumentError.new("agent_radius must be >= 0") unless agent_radius >= 0_f32
      raise ArgumentError.new("max_slope_degrees must be in (0, 90)") unless 0_f32 < max_slope_degrees < 90_f32
      raise ArgumentError.new("max_climb must be >= 0") unless max_climb >= 0_f32
    end

    def to_json_any : JSON::Any
      JSON::Any.new({
        "cell_size"         => JSON::Any.new(cell_size.to_f64),
        "agent_height"      => JSON::Any.new(agent_height.to_f64),
        "agent_radius"      => JSON::Any.new(agent_radius.to_f64),
        "max_slope_degrees" => JSON::Any.new(max_slope_degrees.to_f64),
        "max_climb"         => JSON::Any.new(max_climb.to_f64),
      })
    end

    def self.from_json_any(node : JSON::Any) : self
      obj = node.as_h? || raise ArgumentError.new("BakeSettings must be an object")
      new(
        cell_size: read_f32(obj, "cell_size", 0.5),
        agent_height: read_f32(obj, "agent_height", 1.8),
        agent_radius: read_f32(obj, "agent_radius", 0.35),
        max_slope_degrees: read_f32(obj, "max_slope_degrees", 45.0),
        max_climb: read_f32(obj, "max_climb", 0.5),
      )
    end

    private def self.read_f32(obj : Hash(String, JSON::Any), key : String, default : Float64) : Float32
      (obj[key]?.try { |val| val.as_f? || val.as_i64?.try(&.to_f64) } || default).to_f32
    end
  end

  # Explicit traversal jump/ladder/portal connecting two navmesh positions.
  record OffMeshLink,
    id : String,
    start : Vec3,
    finish : Vec3,
    bidirectional : Bool = true,
    area : Int32 = 1,
    cost_multiplier : Float32 = 1.0_f32 do
    def to_json_any : JSON::Any
      JSON::Any.new({
        "id"              => JSON::Any.new(id),
        "start"           => JSON::Any.new([start.x, start.y, start.z].map { |val| JSON::Any.new(val.to_f64) }),
        "finish"          => JSON::Any.new([finish.x, finish.y, finish.z].map { |val| JSON::Any.new(val.to_f64) }),
        "bidirectional"   => JSON::Any.new(bidirectional),
        "area"            => JSON::Any.new(area.to_i64),
        "cost_multiplier" => JSON::Any.new(cost_multiplier.to_f64),
      })
    end

    def self.from_json_any(node : JSON::Any) : self
      obj = node.as_h? || raise ArgumentError.new("OffMeshLink must be an object")
      id = obj["id"]?.try(&.as_s?) || raise ArgumentError.new("OffMeshLink requires id")
      start_arr = obj["start"].as_a.map { |val| (val.as_f? || val.as_i64.to_f64).to_f32 }
      finish_arr = obj["finish"].as_a.map { |val| (val.as_f? || val.as_i64.to_f64).to_f32 }
      new(id, Vec3.new(start_arr[0], start_arr[1], start_arr[2]), Vec3.new(finish_arr[0], finish_arr[1], finish_arr[2]),
        bidirectional: obj["bidirectional"]?.try(&.as_bool?) != false,
        area: obj["area"]?.try(&.as_i?) || 1,
        cost_multiplier: (obj["cost_multiplier"]?.try { |val| val.as_f? || val.as_i64?.try(&.to_f64) } || 1.0).to_f32)
    end
  end

  # Dynamic cylindrical obstacle that blocks walkable cells at runtime without rebaking.
  record DynamicObstacle, id : String, center : Vec3, radius : Float32, height : Float32 = 2.0_f32

  # Baked 3D navigation surface supporting A* pathfinding, string-pulled smooth
  # paths, area costs, off-mesh links, dynamic obstacles, and `.navmesh.json`
  # serialization.
  class NavMesh
    VERSION = 1

    getter settings : BakeSettings
    getter origin : Vec3
    getter cols : Int32
    getter rows : Int32
    getter heights : Array(Float32?)
    getter areas : Array(Int32)
    getter off_mesh_links : Array(OffMeshLink)
    getter obstacles = {} of String => DynamicObstacle
    getter obstacle_revision : UInt64 = 0_u64

    @blocked_cells = Set(Int32).new

    def initialize(@settings : BakeSettings, @origin : Vec3, @cols : Int32, @rows : Int32,
                   @heights : Array(Float32?), @areas : Array(Int32),
                   @off_mesh_links : Array(OffMeshLink) = [] of OffMeshLink)
      raise ArgumentError.new("NavMesh dimensions must match heights/areas") unless @cols * @rows == @heights.size && @heights.size == @areas.size
    end

    def walkable_count : Int32
      @heights.count { |val| !val.nil? }
    end

    def cell_world(col : Int32, row : Int32) : Vec3
      y = @heights[row * @cols + col] || @origin.y
      Vec3.new(@origin.x + (col + 0.5_f32) * @settings.cell_size, y, @origin.z + (row + 0.5_f32) * @settings.cell_size)
    end

    def cell_at(point : Vec3) : Tuple(Int32, Int32)?
      col = ((point.x - @origin.x) / @settings.cell_size).floor.to_i
      row = ((point.z - @origin.z) / @settings.cell_size).floor.to_i
      return unless 0 <= col < @cols && 0 <= row < @rows
      {col, row}
    end

    def walkable_cell?(col : Int32, row : Int32) : Bool
      return false unless 0 <= col < @cols && 0 <= row < @rows
      idx = row * @cols + col
      !@heights[idx].nil? && !@blocked_cells.includes?(idx)
    end

    # Finds the nearest walkable cell index to *point* within *search_radius* cells.
    def nearest_walkable(point : Vec3, search_radius : Int32 = 4) : Int32?
      base_col = ((point.x - @origin.x) / @settings.cell_size).floor.to_i.clamp(0, @cols - 1)
      base_row = ((point.z - @origin.z) / @settings.cell_size).floor.to_i.clamp(0, @rows - 1)
      return base_row * @cols + base_col if walkable_cell?(base_col, base_row)

      best : Int32? = nil
      best_dist = Float32::INFINITY
      (-search_radius..search_radius).each do |row_off|
        (-search_radius..search_radius).each do |col_off|
          col, row = base_col + col_off, base_row + row_off
          next unless walkable_cell?(col, row)
          pos = cell_world(col, row)
          dist = (pos - point).length
          if dist < best_dist
            best_dist = dist
            best = row * @cols + col
          end
        end
      end
      best
    end

    # Assigns area tag *area_id* to every walkable cell within *radius* of *center*.
    def set_area(center : Vec3, radius : Float32, area_id : Int32) : Nil
      r2 = radius * radius
      @rows.times do |row|
        @cols.times do |col|
          idx = row * @cols + col
          next if @heights[idx].nil?
          pos = cell_world(col, row)
          dx, dz = pos.x - center.x, pos.z - center.z
          @areas[idx] = area_id if dx * dx + dz * dz <= r2
        end
      end
    end

    def add_off_mesh_link(link : OffMeshLink) : Nil
      @off_mesh_links << link
    end

    def add_obstacle(obstacle : DynamicObstacle) : Nil
      @obstacles[obstacle.id] = obstacle
      rebuild_obstacle_mask
    end

    def remove_obstacle(id : String) : Bool
      removed = !@obstacles.delete(id).nil?
      rebuild_obstacle_mask if removed
      removed
    end

    # Finds a taut, string-pulled 3D path from *start* to *goal*, respecting
    # area cost multipliers, off-mesh links, and dynamic obstacles.
    def find_path(start : Vec3, goal : Vec3, *,
                  area_costs : Hash(Int32, Float32) = {} of Int32 => Float32) : Array(Vec3)?
      src = nearest_walkable(start) || return
      dst = nearest_walkable(goal) || return
      return [start, goal] if src == dst

      link_map = build_link_adjacency
      g_score = Array(Float64).new(@heights.size, Float64::INFINITY)
      came_from = Array(Int32).new(@heights.size, -1)
      used_link = Set(Int32).new
      open = MinHeap(Int32).new
      g_score[src] = 0.0
      open.push(cell_distance(src, dst), src)

      until open.empty?
        _, current = open.pop
        if current == dst
          raw = reconstruct_cells(came_from, src, dst)
          return smooth_path(start, goal, raw, used_link)
        end
        expand_neighbors(current, dst, g_score, came_from, open, area_costs, link_map, used_link)
      end
      nil
    end

    def to_json_any : JSON::Any
      JSON::Any.new({
        "version"        => JSON::Any.new(VERSION.to_i64),
        "settings"       => @settings.to_json_any,
        "origin"         => JSON::Any.new([@origin.x, @origin.y, @origin.z].map { |val| JSON::Any.new(val.to_f64) }),
        "cols"           => JSON::Any.new(@cols.to_i64),
        "rows"           => JSON::Any.new(@rows.to_i64),
        "heights"        => JSON::Any.new(@heights.map { |val| val ? JSON::Any.new(val.to_f64) : JSON::Any.new(nil) }),
        "areas"          => JSON::Any.new(@areas.map { |val| JSON::Any.new(val.to_i64) }),
        "off_mesh_links" => JSON::Any.new(@off_mesh_links.map(&.to_json_any)),
      })
    end

    def to_json : String
      to_json_any.to_pretty_json + "\n"
    end

    def self.from_json(source : String | JSON::Any) : self
      tree = source.is_a?(String) ? JSON.parse(source) : source
      obj = tree.as_h? || raise ArgumentError.new("NavMesh must be a JSON object")
      ver = obj["version"]?.try(&.as_i?) || raise ArgumentError.new("NavMesh requires version")
      raise ArgumentError.new("Unsupported NavMesh version #{ver}") unless ver == VERSION
      settings = BakeSettings.from_json_any(obj["settings"])
      orig = obj["origin"].as_a.map { |val| (val.as_f? || val.as_i64.to_f64).to_f32 }
      cols = obj["cols"].as_i
      rows = obj["rows"].as_i
      heights = obj["heights"].as_a.map { |val| val.raw.nil? ? nil : (val.as_f? || val.as_i64.to_f64).to_f32 }
      areas = obj["areas"].as_a.map(&.as_i)
      links = (obj["off_mesh_links"]?.try(&.as_a?) || [] of JSON::Any).map { |item| OffMeshLink.from_json_any(item) }
      new(settings, Vec3.new(orig[0], orig[1], orig[2]), cols, rows, heights, areas, links)
    end

    def self.load(source : Content::Source) : self
      from_json(source.open(&.gets_to_end))
    end

    private def rebuild_obstacle_mask : Nil
      @blocked_cells.clear
      @obstacles.each_value do |obs|
        eff_r = obs.radius + @settings.agent_radius
        r2 = eff_r * eff_r
        min_c = ((obs.center.x - eff_r - @origin.x) / @settings.cell_size).floor.to_i.clamp(0, @cols - 1)
        max_c = ((obs.center.x + eff_r - @origin.x) / @settings.cell_size).ceil.to_i.clamp(0, @cols - 1)
        min_r = ((obs.center.z - eff_r - @origin.z) / @settings.cell_size).floor.to_i.clamp(0, @rows - 1)
        max_r = ((obs.center.z + eff_r - @origin.z) / @settings.cell_size).ceil.to_i.clamp(0, @rows - 1)
        (min_r..max_r).each do |row|
          (min_c..max_c).each do |col|
            idx = row * @cols + col
            next if @heights[idx].nil?
            pos = cell_world(col, row)
            dx, dz = pos.x - obs.center.x, pos.z - obs.center.z
            @blocked_cells << idx if dx * dx + dz * dz <= r2
          end
        end
      end
      @obstacle_revision += 1
    end

    private def build_link_adjacency : Hash(Int32, Array(Tuple(Int32, Float64, Int32)))
      adj = {} of Int32 => Array(Tuple(Int32, Float64, Int32))
      @off_mesh_links.each do |link|
        a = nearest_walkable(link.start)
        b = nearest_walkable(link.finish)
        next unless a && b && a != b
        dist = (link.finish - link.start).length.to_f64 * link.cost_multiplier
        (adj[a] ||= [] of Tuple(Int32, Float64, Int32)) << {b, dist, link.area}
        if link.bidirectional
          (adj[b] ||= [] of Tuple(Int32, Float64, Int32)) << {a, dist, link.area}
        end
      end
      adj
    end

    private def expand_neighbors(current : Int32, dst : Int32, g_score : Array(Float64),
                                 came_from : Array(Int32), open : MinHeap(Int32),
                                 area_costs : Hash(Int32, Float32),
                                 link_map : Hash(Int32, Array(Tuple(Int32, Float64, Int32))),
                                 used_link : Set(Int32)) : Nil
      row, col = current.divmod(@cols)
      curr_y = @heights[current] || return
      expand_grid_neighbors(current, row, col, curr_y, dst, g_score, came_from, open, area_costs)
      expand_link_neighbors(current, dst, g_score, came_from, open, area_costs, link_map, used_link)
    end

    private def expand_grid_neighbors(current : Int32, row : Int32, col : Int32, curr_y : Float32, dst : Int32,
                                      g_score : Array(Float64), came_from : Array(Int32),
                                      open : MinHeap(Int32), area_costs : Hash(Int32, Float32)) : Nil
      (-1..1).each do |row_off|
        (-1..1).each do |col_off|
          next if row_off == 0 && col_off == 0
          step_cell(current, row, col, row_off, col_off, curr_y, dst, g_score, came_from, open, area_costs)
        end
      end
    end

    private def step_cell(current : Int32, row : Int32, col : Int32, row_off : Int32, col_off : Int32, curr_y : Float32,
                          dst : Int32, g_score : Array(Float64), came_from : Array(Int32),
                          open : MinHeap(Int32), area_costs : Hash(Int32, Float32)) : Nil
      nc, nr = col + col_off, row + row_off
      return unless walkable_cell?(nc, nr)
      return if row_off != 0 && col_off != 0 && !(walkable_cell?(nc, row) && walkable_cell?(col, nr))
      n_idx = nr * @cols + nc
      n_y = @heights[n_idx] || return
      return if (n_y - curr_y).abs > @settings.max_climb

      step = (row_off != 0 && col_off != 0 ? ::Math.sqrt(2.0) : 1.0) * @settings.cell_size
      area_mult = (area_costs[@areas[n_idx]]? || 1.0_f32).to_f64
      tentative = g_score[current] + step * area_mult
      return unless tentative < g_score[n_idx]
      g_score[n_idx] = tentative
      came_from[n_idx] = current
      open.push(tentative + cell_distance(n_idx, dst), n_idx)
    end

    private def expand_link_neighbors(current : Int32, dst : Int32, g_score : Array(Float64),
                                      came_from : Array(Int32), open : MinHeap(Int32),
                                      area_costs : Hash(Int32, Float32),
                                      link_map : Hash(Int32, Array(Tuple(Int32, Float64, Int32))),
                                      used_link : Set(Int32)) : Nil
      link_map[current]?.try &.each do |target_idx, link_dist, link_area|
        area_mult = (area_costs[link_area]? || 1.0_f32).to_f64
        tentative = g_score[current] + link_dist * area_mult
        next unless tentative < g_score[target_idx]
        g_score[target_idx] = tentative
        came_from[target_idx] = current
        used_link << target_idx
        open.push(tentative + cell_distance(target_idx, dst), target_idx)
      end
    end

    private def cell_distance(a : Int32, b : Int32) : Float64
      ar, ac = a.divmod(@cols)
      br, bc = b.divmod(@cols)
      ::Math.hypot((ac - bc).to_f64, (ar - br).to_f64) * @settings.cell_size
    end

    private def reconstruct_cells(came_from : Array(Int32), src : Int32, dst : Int32) : Array(Int32)
      cells = [] of Int32
      curr = dst
      while curr != -1
        cells << curr
        break if curr == src
        curr = came_from[curr]
      end
      cells.reverse!
    end

    # String-pulls a cell corridor via grid line-of-sight checks while keeping
    # off-mesh link endpoints intact.
    private def smooth_path(start : Vec3, goal : Vec3, cells : Array(Int32), used_link : Set(Int32)) : Array(Vec3)
      result = [start]
      anchor = 0
      while anchor < cells.size - 1
        furthest = anchor + 1
        ((anchor + 2)...cells.size).each do |candidate|
          break if used_link.includes?(cells[candidate]) || used_link.includes?(cells[candidate - 1])
          break unless line_walkable?(cells[anchor], cells[candidate])
          furthest = candidate
        end
        if furthest < cells.size - 1
          row, col = cells[furthest].divmod(@cols)
          result << cell_world(col, row)
        end
        anchor = furthest
      end
      result << goal
      result
    end

    private def line_walkable?(idx_a : Int32, idx_b : Int32) : Bool
      r0, c0 = idx_a.divmod(@cols)
      r1, c1 = idx_b.divmod(@cols)
      steps = {(c1 - c0).abs, (r1 - r0).abs}.max * 2
      return true if steps == 0
      prev_y = @heights[idx_a] || return false
      (1..steps).each do |step|
        t = step.to_f64 / steps
        c = (c0 + (c1 - c0) * t).round.to_i
        r = (r0 + (r1 - r0) * t).round.to_i
        return false unless walkable_cell?(c, r)
        y = @heights[r * @cols + c] || return false
        return false if (y - prev_y).abs > @settings.max_climb
        prev_y = y
      end
      true
    end
  end

  # Bakes triangle soup (`BakeGeometry`) into a `NavMesh` via slope filtering,
  # heightfield rasterization, and `agent_radius` border erosion.
  module NavMeshBaker
    def self.bake(geometry : BakeGeometry, settings : BakeSettings = BakeSettings.new) : NavMesh
      settings.validate
      raise ArgumentError.new("Cannot bake empty geometry") if geometry.vertices.empty? || geometry.indices.empty?

      min_x = geometry.vertices.min_of(&.x)
      max_x = geometry.vertices.max_of(&.x)
      min_y = geometry.vertices.min_of(&.y)
      min_z = geometry.vertices.min_of(&.z)
      max_z = geometry.vertices.max_of(&.z)

      cols = {((max_x - min_x) / settings.cell_size).ceil.to_i, 1}.max
      rows = {((max_z - min_z) / settings.cell_size).ceil.to_i, 1}.max
      origin = Vec3.new(min_x, min_y, min_z)

      heights = Array(Float32?).new(cols * rows, nil)
      blocked = Array(Bool).new(cols * rows, false)
      min_normal_y = ::Math.cos(settings.max_slope_degrees * ::Math::PI / 180.0).to_f32

      rasterize_triangles(geometry, origin, cols, rows, settings, min_normal_y, heights, blocked)
      erode_walkable(cols, rows, settings, heights, blocked)
      areas = Array(Int32).new(cols * rows, 0)
      NavMesh.new(settings, origin, cols, rows, heights, areas)
    end

    private def self.rasterize_triangles(geometry : BakeGeometry, origin : Vec3, cols : Int32, rows : Int32,
                                         settings : BakeSettings, min_normal_y : Float32,
                                         heights : Array(Float32?), blocked : Array(Bool)) : Nil
      (0...geometry.indices.size).step(3) do |tri|
        a = geometry.vertices[geometry.indices[tri]]
        b = geometry.vertices[geometry.indices[tri + 1]]
        c = geometry.vertices[geometry.indices[tri + 2]]
        normal = (b - a).cross(c - a).normalized? || next
        walkable = normal.y.abs >= min_normal_y
        rasterize_one(a, b, c, walkable, origin, cols, rows, settings.cell_size, heights, blocked)
      end
    end

    private def self.rasterize_one(a : Vec3, b : Vec3, c : Vec3, walkable : Bool, origin : Vec3,
                                   cols : Int32, rows : Int32, cell : Float32,
                                   heights : Array(Float32?), blocked : Array(Bool)) : Nil
      min_c = (({a.x, b.x, c.x}.min - origin.x) / cell).floor.to_i.clamp(0, cols - 1)
      max_c = (({a.x, b.x, c.x}.max - origin.x) / cell).ceil.to_i.clamp(0, cols - 1)
      min_r = (({a.z, b.z, c.z}.min - origin.z) / cell).floor.to_i.clamp(0, rows - 1)
      max_r = (({a.z, b.z, c.z}.max - origin.z) / cell).ceil.to_i.clamp(0, rows - 1)

      (min_r..max_r).each do |row|
        pz = origin.z + (row + 0.5_f32) * cell
        (min_c..max_c).each do |col|
          px = origin.x + (col + 0.5_f32) * cell
          next unless y = sample_triangle_y(a, b, c, px, pz)
          idx = row * cols + col
          if walkable
            prev = heights[idx]
            heights[idx] = prev ? {prev, y}.max : y
          else
            blocked[idx] = true
          end
        end
      end
    end

    private def self.sample_triangle_y(a : Vec3, b : Vec3, c : Vec3, px : Float32, pz : Float32) : Float32?
      v0x, v0z = c.x - a.x, c.z - a.z
      v1x, v1z = b.x - a.x, b.z - a.z
      v2x, v2z = px - a.x, pz - a.z
      dot00 = v0x * v0x + v0z * v0z
      dot01 = v0x * v1x + v0z * v1z
      dot02 = v0x * v2x + v0z * v2z
      dot11 = v1x * v1x + v1z * v1z
      dot12 = v1x * v2x + v1z * v2z
      denom = dot00 * dot11 - dot01 * dot01
      return if denom.abs < 1e-8_f32
      inv = 1_f32 / denom
      u = (dot11 * dot02 - dot01 * dot12) * inv
      v = (dot00 * dot12 - dot01 * dot02) * inv
      return unless u >= -1e-4_f32 && v >= -1e-4_f32 && (u + v) <= 1.0001_f32
      a.y + u * (c.y - a.y) + v * (b.y - a.y)
    end

    private def self.erode_walkable(cols : Int32, rows : Int32, settings : BakeSettings,
                                    heights : Array(Float32?), blocked : Array(Bool)) : Nil
      erode_cells = (settings.agent_radius / settings.cell_size).floor.to_i
      to_clear = Set(Int32).new
      rows.times do |row|
        cols.times do |col|
          idx = row * cols + col
          next unless blocked[idx]
          (-erode_cells..erode_cells).each do |row_off|
            (-erode_cells..erode_cells).each do |col_off|
              nc, nr = col + col_off, row + row_off
              to_clear << (nr * cols + nc) if 0 <= nc < cols && 0 <= nr < rows
            end
          end
        end
      end
      to_clear.each { |idx| heights[idx] = nil }
    end
  end
end
