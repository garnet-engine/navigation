module Garnet::Navigation
  # Min-heap priority queue for A* search.
  # :nodoc:
  class MinHeap(T)
    @items = [] of Tuple(Float64, T)

    def empty? : Bool
      @items.empty?
    end

    def push(priority : Float64, item : T) : Nil
      idx = @items.size
      @items << {priority, item}
      while idx > 0
        parent = (idx - 1) // 2
        break if @items[parent][0] <= priority
        @items[idx] = @items[parent]
        idx = parent
      end
      @items[idx] = {priority, item}
    end

    def pop : Tuple(Float64, T)
      head = @items.first
      tail = @items.pop
      unless @items.empty?
        idx = 0
        while (left = idx * 2 + 1) < @items.size
          right = left + 1
          child = right < @items.size && @items[right][0] < @items[left][0] ? right : left
          break if @items[child][0] >= tail[0]
          @items[idx] = @items[child]
          idx = child
        end
        @items[idx] = tail
      end
      head
    end
  end

  # 2D grid pathfinder using A* with an admissible Manhattan or octile heuristic,
  # supporting positive per-cell movement costs, optional diagonal steps, and
  # dynamic obstacle cells.
  class Grid
    alias Cell = Tuple(Int32, Int32)

    getter width : Int32
    getter height : Int32
    getter? diagonal : Bool

    @costs : Array(Float32)
    @blocked = Set(Int32).new

    def initialize(@width : Int32, @height : Int32, costs : Indexable(Float32), *, @diagonal : Bool = false)
      unless @width > 0 && @height > 0 && @width.to_i64 * @height == costs.size && costs.all? { |cost| cost.finite? && cost >= 0 }
        raise ArgumentError.new("Invalid grid dimensions or movement costs")
      end
      @costs = costs.to_a.dup
    end

    def block(cell : Cell) : Nil
      if idx = index(cell)
        @blocked << idx
      end
    end

    def unblock(cell : Cell) : Nil
      if idx = index(cell)
        @blocked.delete(idx)
      end
    end

    def walkable?(cell : Cell) : Bool
      idx = index(cell) || return false
      @costs[idx] > 0_f32 && !@blocked.includes?(idx)
    end

    def path(start : Cell, goal : Cell) : Array(Cell)?
      source = index(start) || return
      dest = index(goal) || return
      return unless walkable?(start) && walkable?(goal)
      return [start] if source == dest

      g_score = Array(Float64).new(@costs.size, Float64::INFINITY)
      came_from = Array(Int32).new(@costs.size, -1)
      open = MinHeap(Int32).new
      g_score[source] = 0.0
      open.push(heuristic(start, goal), source)

      until open.empty?
        _, current = open.pop
        return reconstruct(came_from, source, dest) if current == dest

        cy, cx = current.divmod(@width)
        each_neighbor(cx, cy) do |next_x, next_y, step_scale|
          n_idx = next_y * @width + next_x
          next if @costs[n_idx] <= 0_f32 || @blocked.includes?(n_idx)
          tentative = g_score[current] + @costs[n_idx].to_f64 * step_scale
          if tentative < g_score[n_idx]
            g_score[n_idx] = tentative
            came_from[n_idx] = current
            open.push(tentative + heuristic({next_x, next_y}, goal), n_idx)
          end
        end
      end
      nil
    end

    private def index(cell : Cell) : Int32?
      x, y = cell
      y * @width + x if 0 <= x < @width && 0 <= y < @height
    end

    private def heuristic(from : Cell, to : Cell) : Float64
      dx = (from[0] - to[0]).abs.to_f64
      dy = (from[1] - to[1]).abs.to_f64
      if @diagonal
        {dx, dy}.max + (::Math.sqrt(2.0) - 1.0) * {dx, dy}.min
      else
        dx + dy
      end
    end

    private def each_neighbor(x : Int32, y : Int32, & : Int32, Int32, Float64 ->) : Nil
      { {x - 1, y}, {x + 1, y}, {x, y - 1}, {x, y + 1} }.each do |next_x, next_y|
        yield next_x, next_y, 1.0 if 0 <= next_x < @width && 0 <= next_y < @height
      end
      return unless @diagonal
      diag = ::Math.sqrt(2.0)
      { {x - 1, y - 1}, {x + 1, y - 1}, {x - 1, y + 1}, {x + 1, y + 1} }.each do |next_x, next_y|
        next unless 0 <= next_x < @width && 0 <= next_y < @height
        next unless walkable?({next_x, y}) && walkable?({x, next_y})
        yield next_x, next_y, diag
      end
    end

    private def reconstruct(came_from : Array(Int32), source : Int32, dest : Int32) : Array(Cell)
      path = [] of Cell
      curr = dest
      while curr != -1
        path << {curr % @width, curr // @width}
        break if curr == source
        curr = came_from[curr]
      end
      path.reverse!
    end
  end
end
