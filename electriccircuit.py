import tkinter as tk
from tkinter import messagebox, filedialog
import heapq
import random
import math
import time

try:
    from PIL import Image, ImageGrab, ImageOps
    PIL_AVAILABLE = True
except Exception:
    PIL_AVAILABLE = False



def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(grid, start, goal):
    rows = len(grid)
    cols = len(grid[0])

    open_set = []  
    heapq.heappush(open_set, (manhattan(start, goal) + grid[start[0]][start[1]], grid[start[0]][start[1]], start))

    came_from = {}
    g_score = {start: grid[start[0]][start[1]]}
    closed = set()

    nodes_explored = 0

    while open_set:
        f, g, current = heapq.heappop(open_set)
        nodes_explored += 1

        if current in closed:
            continue
        closed.add(current)

        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path, nodes_explored

        r, c = current
        for dr, dc in [(1,0),(-1,0),(0,1),(0,-1)]:
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols:
                if grid[nr][nc] == math.inf:
                    continue
                tentative_g = g_score[current] + grid[nr][nc]
                neighbor = (nr, nc)
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    g_score[neighbor] = tentative_g
                    priority = tentative_g + manhattan(neighbor, goal)
                    heapq.heappush(open_set, (priority, tentative_g, neighbor))
                    came_from[neighbor] = current

    return None, nodes_explored

class CircuitGUI(tk.Tk):
    def __init__(self, rows=15, cols=15, cell_size=36):
        super().__init__()
        self.title("A* Pathfinding - Electric Circuit Optimization")
        self.rows = rows
        self.cols = cols
        self.cell_size = cell_size
        self.canvas_width = cols * cell_size
        self.canvas_height = rows * cell_size
        self.grid = [[1.0 for _ in range(cols)] for _ in range(rows)]
        self.start = None
        self.end = None
        self.path = None
        self.nodes_explored = 0
        self._build_ui()
        self.randomize_resistances()
        self.draw_grid()

    def _build_ui(self):
        control_frame = tk.Frame(self)
        control_frame.pack(side=tk.LEFT, fill=tk.Y, padx=8, pady=8)


        self.canvas = tk.Canvas(self, width=self.canvas_width, height=self.canvas_height, bg='white')
        self.canvas.pack(side=tk.RIGHT, padx=8, pady=8)
        self.canvas.bind('<Button-1>', self.on_canvas_click)

   
        self.mode_var = tk.StringVar(value='obstacle')
        modes = [('Set Start', 'start'), ('Set End', 'end'), ('Toggle Obstacle', 'obstacle')]
        tk.Label(control_frame, text='Click Mode:').pack(anchor='w')
        for txt, val in modes:
            tk.Radiobutton(control_frame, text=txt, variable=self.mode_var, value=val).pack(anchor='w')

    
        tk.Button(control_frame, text='Randomize Resistances', command=self.randomize_resistances).pack(fill='x', pady=4)
        tk.Button(control_frame, text='Run A*', command=self.run_astar).pack(fill='x', pady=4)
        tk.Button(control_frame, text='Reset Grid', command=self.reset_grid).pack(fill='x', pady=4)
        tk.Button(control_frame, text='Save Image', command=self.save_image).pack(fill='x', pady=4)


        self.info_var = tk.StringVar(value='Start: None  End: None  Total Resistance: -')
        tk.Label(control_frame, textvariable=self.info_var, wraplength=180, justify='left').pack(pady=8)

        self.explore_var = tk.StringVar(value='Nodes Explored: 0')
        tk.Label(control_frame, textvariable=self.explore_var).pack()

        tk.Label(control_frame, text='Legend:').pack(anchor='w', pady=(12,0))
        legend = [('white','Free (wire)'),('black','Obstacle'),('green','Start'),('red','End'),('blue','Path')]
        for color, label in legend:
            f = tk.Frame(control_frame)
            f.pack(anchor='w', pady=2)
            c = tk.Canvas(f, width=18, height=12)
            c.create_rectangle(0,0,18,12, fill=color)
            c.pack(side=tk.LEFT)
            tk.Label(f, text=' '+label).pack(side=tk.LEFT)

    def draw_grid(self):
        self.canvas.delete('all')
        for r in range(self.rows):
            for c in range(self.cols):
                x1 = c * self.cell_size
                y1 = r * self.cell_size
                x2 = x1 + self.cell_size
                y2 = y1 + self.cell_size

                val = self.grid[r][c]
                if val == math.inf:
                    color = 'black'
                else:
                    display_val = max(1.0, min(20.0, val))
                    shade = int(255 - (display_val - 1) / 19 * 180)  
                    color = '#%02x%02x%02x' % (shade, shade, shade)

                self.canvas.create_rectangle(x1, y1, x2, y2, fill=color, outline='gray', tags=f'cell_{r}_{c}')

    
        if self.start:
            self._color_cell(self.start, 'green')
        if self.end:
            self._color_cell(self.end, 'red')

  
        if self.path:
            for node in self.path:
                if node == self.start or node == self.end:
                    continue
                self._color_cell(node, 'blue')

        for r in range(self.rows):
            for c in range(self.cols):
                val = self.grid[r][c]
                if val != math.inf:
                    x = c * self.cell_size + self.cell_size/2
                    y = r * self.cell_size + self.cell_size/2
                    self.canvas.create_text(x, y, text=f"{val:.1f}", font=("Arial", 8))

    def _color_cell(self, pos, color):
        r, c = pos
        x1 = c * self.cell_size
        y1 = r * self.cell_size
        x2 = x1 + self.cell_size
        y2 = y1 + self.cell_size
        self.canvas.create_rectangle(x1, y1, x2, y2, fill=color, outline='gray')

    def on_canvas_click(self, event):
        c = event.x // self.cell_size
        r = event.y // self.cell_size
        if not (0 <= r < self.rows and 0 <= c < self.cols):
            return
        mode = self.mode_var.get()
        if mode == 'start':
            self.start = (r, c)
            if self.start == self.end:
                self.end = None
        elif mode == 'end':
            self.end = (r, c)
            if self.end == self.start:
                self.start = None
        else:  
            if self.grid[r][c] == math.inf:
                self.grid[r][c] = random.uniform(1.0, 10.0)
            else:
                self.grid[r][c] = math.inf

        self.path = None
        self.update_info()
        self.draw_grid()

    def randomize_resistances(self):
        for r in range(self.rows):
            for c in range(self.cols):
            
                if random.random() < 0.08:
                    self.grid[r][c] = math.inf
                else:
               
                    self.grid[r][c] = round(random.uniform(1.0, 12.0), 1)
        self.start = None
        self.end = None
        self.path = None
        self.nodes_explored = 0
        self.update_info()
        self.draw_grid()

    def run_astar(self):
        if not self.start or not self.end:
            messagebox.showwarning("Missing Points", "Please set both Start and End points before running A*.")
            return
        if self.grid[self.start[0]][self.start[1]] == math.inf or self.grid[self.end[0]][self.end[1]] == math.inf:
            messagebox.showwarning("Invalid Points", "Start or End is an obstacle.")
            return

        start_time = time.time()
        result, nodes = astar(self.grid, self.start, self.end)
        elapsed = time.time() - start_time

        self.nodes_explored = nodes
        self.explore_var.set(f"Nodes Explored: {nodes}  Time: {elapsed:.3f}s")

        if result:
           
            total_res = sum(self.grid[r][c] for r,c in result)
            self.path = result
            self.update_info(total_res)
            self.draw_grid()
        else:
            messagebox.showinfo("No Path", "A* could not find a path between Start and End.")

    def reset_grid(self):
        for r in range(self.rows):
            for c in range(self.cols):
                self.grid[r][c] = 1.0
        self.start = None
        self.end = None
        self.path = None
        self.nodes_explored = 0
        self.update_info()
        self.draw_grid()

    def update_info(self, total_res=None):
        s = f"Start: {self.start}  End: {self.end}  Total Resistance: "
        s += f"{total_res:.2f}" if total_res is not None else "-"
        self.info_var.set(s)
    def save_image(self):
        filetypes = [('PNG Image','*.png'), ('PostScript','*.ps')]
        default = 'circuit_path.png'
        path = filedialog.asksaveasfilename(defaultextension='.png', filetypes=filetypes, initialfile=default)
        if not path:
            return
        try:
            if PIL_AVAILABLE:
            
                self.update()
                x = self.winfo_rootx() + self.canvas.winfo_x()
                y = self.winfo_rooty() + self.canvas.winfo_y()
                x1 = x + self.canvas.winfo_width()
                y1 = y + self.canvas.winfo_height()
                img = ImageGrab.grab(bbox=(x, y, x1, y1))
          
                if path.lower().endswith('.png'):
                    img.save(path)
                else:
                    img.save(path)
                messagebox.showinfo('Saved', f'Saved image to {path}')
            else:  
                ps = path + '.ps' if not path.lower().endswith('.ps') else path
                self.canvas.postscript(file=ps)
                messagebox.showinfo('Saved', f'Saved canvas as PostScript: {ps}\nUse an image converter to get PNG.')
        except Exception as e:
            messagebox.showerror('Save Error', f'Could not save image: {e}')
if __name__ == '__main__':
    app = CircuitGUI(rows=15, cols=15, cell_size=40)
    app.mainloop()
