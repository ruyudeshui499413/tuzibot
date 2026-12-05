"""用桌面界面配置棚舍，向 ROS 2 规划节点请求路线。"""

from dataclasses import asdict
import json
from math import cos, hypot, radians, sin
import tkinter as tk
from tkinter import filedialog, ttk
from uuid import uuid4

import rclpy
from std_msgs.msg import String

from .layout import HEADLAND, REFILL_PORT, Layout, Pose, Station


class PlannerWindow:
    def __init__(self, root, node):
        self.root, self.node = root, node
        self.model = Layout()
        self.route = []
        self.request_id = None
        self.zoom = 1.0
        self.map_mode = tk.StringVar(value='start')
        self.status = tk.StringVar(value='点击地图设起点，选择笼位或料站后规划。')
        self.publisher = node.create_publisher(String, 'request', 10)
        self.subscription = node.create_subscription(String, 'response', self.on_reply, 10)
        self.root.title('Tuzibot 兔棚地图与路线规划')
        self.root.geometry('1280x850')
        self.root.minsize(950, 690)
        ttk.Style().theme_use('clam')
        self.sidebar = ttk.Frame(root, padding=14)
        self.sidebar.pack(side=tk.LEFT, fill=tk.Y)
        self.view = ttk.Frame(root, padding=(0, 12, 14, 12))
        self.view.pack(side=tk.RIGHT, expand=True, fill=tk.BOTH)
        self.build_controls()
        self.build_map()
        self.refresh()
        root.after(25, self.poll)
        root.after(350, self.initial_route)

    def choice(self, parent, row, label, field, choices=None, width=12):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky='w', padx=6, pady=3)
        widget = (ttk.Combobox(parent, textvariable=field, values=choices, state='readonly', width=width)
                  if choices is not None else ttk.Entry(parent, textvariable=field, width=width+2))
        widget.grid(row=row, column=1, sticky='ew', padx=6, pady=3)
        return widget

    def initial_route(self):
        if self.request_id is not None:
            return
        if self.publisher.get_subscription_count():
            self.run_plan()
        else:
            self.root.after(350, self.initial_route)

    def build_controls(self):
        conf = ttk.LabelFrame(self.sidebar, text='棚舍规格', padding=4)
        conf.pack(fill='x', pady=(0, 8))
        self.rows, self.tiers, self.bays = (tk.StringVar(value=v) for v in ('2', '2', '20'))
        self.pitch, self.aisle, self.depth = (tk.StringVar(value=v) for v in ('0.40', '1.20', '2.10'))
        self.choice(conf, 0, '双面笼列数', self.rows, (2, 3, 4))
        self.choice(conf, 1, '层数', self.tiers, (1, 2, 3, 4))
        self.choice(conf, 2, '每排每层笼位', self.bays)
        self.choice(conf, 3, '笼位节距（m）', self.pitch)
        self.choice(conf, 4, '过道净宽（m）', self.aisle)
        self.choice(conf, 5, '笼架外宽（m）', self.depth)
        ttk.Button(conf, text='生成地图', command=self.apply).grid(row=6, column=0, columnspan=2, sticky='ew', padx=6, pady=5)
        ttk.Button(conf, text='保存配置', command=self.save).grid(row=7, column=0, sticky='ew', padx=6)
        ttk.Button(conf, text='载入配置', command=self.load).grid(row=7, column=1, sticky='ew', padx=6)

        stations = ttk.LabelFrame(self.sidebar, text='料站', padding=4)
        stations.pack(fill='x', pady=(0, 8))
        self.station_name = tk.StringVar(value='料仓 B')
        self.station_end = tk.StringVar(value='X 正端')
        self.station_aisle = tk.StringVar(value='1')
        self.choice(stations, 0, '名称', self.station_name)
        self.choice(stations, 1, '地图端点', self.station_end, ('X 负端', 'X 正端'))
        self.station_aisle_box = self.choice(stations, 2, '过道编号', self.station_aisle, (0, 1, 2))
        ttk.Button(stations, text='添加料站', command=self.add_station).grid(row=3, column=0, columnspan=2, sticky='ew', padx=6)
        self.station_list = tk.Listbox(stations, height=2, exportselection=False)
        self.station_list.grid(row=4, column=0, columnspan=2, sticky='ew', padx=6, pady=4)
        ttk.Button(stations, text='设为主料仓', command=self.set_primary_station).grid(row=5, column=0, sticky='ew', padx=6)
        ttk.Button(stations, text='移除料站', command=self.remove_station).grid(row=5, column=1, sticky='ew', padx=6)

        motion = ttk.LabelFrame(self.sidebar, text='起点与目标', padding=4)
        motion.pack(fill='x', pady=(0, 8))
        self.x, self.y, self.yaw = (tk.StringVar(value=v) for v in ('0.8', '0.825', '0'))
        self.choice(motion, 0, '起点 X（m）', self.x)
        self.choice(motion, 1, '起点 Y（m）', self.y)
        self.choice(motion, 2, '航向（°）', self.yaw)
        self.kind = tk.StringVar(value='笼位')
        self.choice(motion, 3, '目标类型', self.kind, ('笼位', '料站'))
        self.row, self.tier, self.bay = (tk.StringVar(value=v) for v in ('1', '2', '12'))
        self.row_box = self.choice(motion, 4, '排号', self.row, (1, 2, 3, 4))
        self.tier_box = self.choice(motion, 5, '层号', self.tier, (1, 2))
        self.bay_box = self.choice(motion, 6, '笼位号', self.bay, tuple(range(1, 21)))
        self.target_station = tk.StringVar(value='料仓 A')
        self.station_box = self.choice(motion, 7, '目标料站', self.target_station, ())
        ttk.Button(motion, text='规划路线', command=self.run_plan).grid(row=8, column=0, columnspan=2, sticky='ew', padx=6, pady=6)

    def build_map(self):
        header = ttk.Frame(self.view)
        header.pack(fill='x', pady=(0, 7))
        ttk.Label(header, text='棚舍路线规划', font=('TkDefaultFont', 16, 'bold')).pack(side=tk.LEFT)
        for label, mode in (('点选起点', 'start'), ('点选笼位或料站', 'target')):
            ttk.Radiobutton(header, text=label, variable=self.map_mode, value=mode).pack(side=tk.LEFT, padx=5)
        ttk.Button(header, text='放大', command=lambda: self.adjust_zoom(1.35)).pack(side=tk.RIGHT)
        ttk.Button(header, text='缩小', command=lambda: self.adjust_zoom(1/1.35)).pack(side=tk.RIGHT)
        frame = ttk.Frame(self.view)
        frame.pack(expand=True, fill='both')
        self.canvas = tk.Canvas(frame, bg='#eff4f4', highlightthickness=0)
        horizontal = ttk.Scrollbar(frame, orient='horizontal', command=self.canvas.xview)
        vertical = ttk.Scrollbar(frame, orient='vertical', command=self.canvas.yview)
        self.canvas.configure(xscrollcommand=horizontal.set, yscrollcommand=vertical.set)
        self.canvas.grid(row=0, column=0, sticky='nsew')
        horizontal.grid(row=1, column=0, sticky='ew')
        vertical.grid(row=0, column=1, sticky='ns')
        frame.rowconfigure(0, weight=1)
        frame.columnconfigure(0, weight=1)
        self.canvas.bind('<Configure>', lambda _: self.draw())
        self.canvas.bind('<Button-1>', self.click)
        ttk.Label(self.view, text='蓝绿线正走　紫色线倒走　圆点原地转向　橙色朝夹爪侧　黄色朝车头补料端').pack(anchor='w', pady=4)
        ttk.Label(self.view, textvariable=self.status, wraplength=820, foreground='#21554f').pack(anchor='w')

    def apply(self, stations=None):
        try:
            self.model = Layout(int(self.rows.get()), int(self.tiers.get()), int(self.bays.get()),
                                float(self.pitch.get()), float(self.aisle.get()), float(self.depth.get()),
                                self.model.stations if stations is None else stations)
        except ValueError as error:
            self.status.set(str(error))
            return False
        self.route = []
        self.status.set(f'已生成 {self.model.row_count} 排，共 {self.model.row_count * self.model.tiers * self.model.bays} 个笼位')
        self.refresh()
        self.send(None)
        return True

    def refresh(self):
        m = self.model
        for field, dropdown, upper in ((self.row, self.row_box, m.row_count), (self.bay, self.bay_box, m.bays),
                                       (self.tier, self.tier_box, m.tiers), (self.station_aisle, self.station_aisle_box, m.rows)):
            lower = 0 if field is self.station_aisle else 1
            choices = tuple(range(lower, upper+1))
            dropdown.configure(values=choices)
            if field.get() not in map(str, choices):
                field.set(str(choices[0]))
        self.station_list.delete(0, tk.END)
        for index, station in enumerate(m.stations):
            label = '主料仓' if index == 0 else ('棚头' if station.end == m.head_end else '棚尾')
            self.station_list.insert(tk.END, f'{station.name} · {label} / 道 {station.aisle}')
        names = tuple(s.name for s in m.stations)
        self.station_box.configure(values=names)
        if self.target_station.get() not in names:
            self.target_station.set(names[0] if names else '')
        self.draw()

    def add_station(self):
        end = 'near' if self.station_end.get() == 'X 负端' else 'far'
        station = Station(self.station_name.get().strip(), end, int(self.station_aisle.get()))
        self.apply((*self.model.stations, station))

    def set_primary_station(self):
        selected = self.station_list.curselection()
        if selected and selected[0] != 0:
            index = selected[0]
            stations = self.model.stations
            self.apply((stations[index], *stations[:index], *stations[index+1:]))

    def remove_station(self):
        selected = self.station_list.curselection()
        if selected:
            self.apply(tuple(s for i, s in enumerate(self.model.stations) if i != selected[0]))

    def save(self):
        path = filedialog.asksaveasfilename(defaultextension='.json', filetypes=[('JSON', '*.json')])
        if path:
            try:
                with open(path, 'w', encoding='utf-8') as output:
                    json.dump(asdict(self.model), output, ensure_ascii=False, indent=2)
            except OSError as error:
                self.status.set(str(error))

    def load(self):
        path = filedialog.askopenfilename(filetypes=[('JSON', '*.json')])
        if path:
            try:
                with open(path, encoding='utf-8') as source:
                    model = Layout.from_dict(json.load(source))
                for field in ('rows', 'tiers', 'bays', 'pitch', 'aisle', 'depth'):
                    getattr(self, field).set(getattr(model, 'rack_depth' if field == 'depth' else field))
                self.apply(model.stations)
            except (OSError, TypeError, ValueError, AttributeError) as error:
                self.status.set(str(error))

    def source(self):
        return Pose(float(self.x.get()), float(self.y.get()), radians(float(self.yaw.get())))

    def run_plan(self):
        try:
            target = (dict(kind='cage', row=int(self.row.get()), tier=int(self.tier.get()), bay=int(self.bay.get()))
                      if self.kind.get() == '笼位' else dict(kind='station', name=self.target_station.get()))
            self.send(target)
        except ValueError as error:
            self.status.set(str(error))

    def send(self, target):
        request = dict(id=uuid4().hex, layout=asdict(self.model), target=target)
        if target:
            request['start'] = asdict(self.source())
            self.target_label = ('{row} 排 {tier} 层 {bay} 号'.format(**target)
                                 if target['kind'] == 'cage' else target['name'])
            self.status.set('规划中…')
        self.request_id = request['id']
        self.publisher.publish(String(data=json.dumps(request, ensure_ascii=False)))
        self.root.after(6000, lambda: self.check_reply(request['id']))

    def check_reply(self, request_id):
        if request_id == self.request_id and self.status.get() == '规划中…':
            self.status.set('未收到 ROS 2 规划结果，请检查规划节点。')

    def on_reply(self, message):
        reply = json.loads(message.data)
        if reply.get('id') != self.request_id:
            return
        self.route = reply.get('steps', [])
        if not reply['ok']:
            self.status.set(reply['error'])
        elif self.route:
            distance = sum(hypot(a['x']-b['x'], a['y']-b['y']) for a, b in zip(self.route, self.route[1:]))
            turns = sum(step['action'] == 'turn' for step in self.route)
            yaw = self.route[-1]['yaw'] * 180/3.141592653589793
            self.status.set(f'{self.target_label}，路线 {distance:.2f} m，原地转向 {turns} 次，目标航向 {yaw:.0f}°')
        self.draw()

    def poll(self):
        if rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0)
            self.root.after(25, self.poll)

    def adjust_zoom(self, factor):
        self.zoom = max(1.0, min(35.0, self.zoom*factor))
        self.draw()

    def screen(self, x, y):
        along, across = self.model.head_view(x, y)
        return 30+(along+HEADLAND)*self.scale, 28+across*self.scale

    def click(self, event):
        m = self.model
        along = (self.canvas.canvasx(event.x)-30)/self.scale-HEADLAND
        across = (self.canvas.canvasy(event.y)-28)/self.scale
        x, y = m.head_view(along, across)
        if self.map_mode.get() == 'start':
            self.x.set(f'{x:.3f}')
            self.y.set(f'{y:.3f}')
            self.request_id = 'manual-start'
            self.route = []
            self.status.set('起点已更新，可修改航向或点击规划。')
            self.draw()
            return
        for station in m.stations:
            pose = m.station_pose(station)
            if hypot(x-pose.x, y-pose.y) <= 0.5:
                self.kind.set('料站')
                self.target_station.set(station.name)
                self.run_plan()
                return
        for column in range(1, m.rows+1):
            low, high = m.rack_bounds(column)
            if 0 <= x < m.length and low <= y <= high:
                self.kind.set('笼位')
                face = 'south' if y < (low+high)/2 else 'north'
                self.row.set(str(m.logical_row(column, face)))
                self.bay.set(str(m.logical_bay(int(x/m.pitch)+1)))
                self.run_plan()
                return

    def draw(self):
        c, m = self.canvas, self.model
        c.delete('all')
        self.scale = max(0.7, min((c.winfo_width()-60)/(m.length+2*HEADLAND),
                                  (c.winfo_height()-56)/m.width))*self.zoom
        c.configure(scrollregion=(0, 0, max(c.winfo_width(), 60+(m.length+2*HEADLAND)*self.scale),
                                  max(c.winfo_height(), 56+m.width*self.scale)))
        c.create_rectangle(*self.screen(-HEADLAND,m.width), *self.screen(m.length+HEADLAND,0),
                           fill='#faf7ef', outline='#9bacad')
        for x in m.crosses:
            c.create_line(*self.screen(x,0.50), *self.screen(x,m.width-0.50), fill='#c6a53b', width=2)
        for _, face, y in m.lanes():
            color = '#d6a92f' if face == 'south' else '#5d90b7'
            c.create_line(*self.screen(m.crosses[0],y), *self.screen(m.crosses[1],y), fill=color, width=2)
        for column in range(1, m.rows+1):
            low, high = m.rack_bounds(column)
            c.create_rectangle(*self.screen(0,high), *self.screen(m.length,low), fill='#dce6e4', outline='#9bacad')
            for bay in range(1,m.bays):
                c.create_line(*self.screen(bay*m.pitch,low), *self.screen(bay*m.pitch,high), fill='#bbc9c8')
            head_x = m.length if m.head_end == 'far' else 0
            for face, y in (('south', (3*low+high)/4), ('north', (low+3*high)/4)):
                sx, sy = self.screen(head_x, y)
                c.create_text(sx+6, sy, text=f'{m.logical_row(column, face)} 排', anchor='w', fill='#254850')
        c.create_text(30, 14, text='棚头 · 1 号', anchor='w', fill='#254850')
        c.create_text(30+(m.length+2*HEADLAND)*self.scale, 14,
                      text=f'棚尾 · {m.bays} 号', anchor='e', fill='#254850')
        for station in m.stations:
            pose = m.station_pose(station)
            x,y = self.screen(pose.x,pose.y)
            cross = m.crosses[0] if station.end == 'near' else m.crosses[1]
            c.create_line(x,y,*self.screen(cross,pose.y),fill='#c6a53b',width=2)
            port_x, port_y = self.screen(pose.x+REFILL_PORT*cos(pose.yaw), pose.y)
            c.create_rectangle(port_x-5,port_y-5,port_x+5,port_y+5,fill='#ffd058',outline='#997000')
            c.create_text(port_x,port_y-13,text=station.name,fill='#70530c')
        for a,b in zip(self.route,self.route[1:]):
            p,q = self.screen(a['x'],a['y']),self.screen(b['x'],b['y'])
            if b['action'] == 'turn':
                x,y=q
                c.create_oval(x-4,y-4,x+4,y+4,outline='#6a607a',width=2)
            else:
                color = '#8655b0' if b['action'] == 'reverse' else '#007b78'
                c.create_line(*p,*q,fill=color,width=3,arrow=tk.LAST,dash=(6,4) if b['action']=='reverse' else ())
        try:
            self.robot(self.source(), '#214d58')
        except (ValueError, OverflowError, tk.TclError):
            pass
        if self.route:
            goal = self.route[-1]
            self.robot(Pose(goal['x'],goal['y'],goal['yaw']), '#057b76')

    def robot(self, pose, color):
        def point(fwd, left):
            return self.screen(pose.x+fwd*cos(pose.yaw)-left*sin(pose.yaw),
                               pose.y+fwd*sin(pose.yaw)+left*cos(pose.yaw))
        c = self.canvas
        c.create_polygon(*(v for f,l in ((-.475,-.28),(.475,-.28),(.475,.28),(-.475,.28))
                           for v in point(f,l)), fill=color, outline='white')
        c.create_line(*point(0,.25),*point(0,.63),fill='#f08339',width=3,arrow=tk.LAST)
        c.create_line(*point(.16,0),*point(.68,0),fill='#f1ba3d',width=3,arrow=tk.LAST)


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('barn_planner_gui')
    try:
        root = tk.Tk()
        PlannerWindow(root, node)
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
