"""Whole-map generation and native terrain previews in a desktop window."""

import os
import queue
import secrets
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from review_runner import ROOT, MapSettings, run_batch


LAND_TYPES = {
    "内陆": "inland",
    "山地": "mountainous",
    "群岛": "archipelago",
    "大岛屿": "continent",
    "大岛屿群": "team-continent",
}
SLIDERS = (
    ("矿物密度", "ore"), ("坡度密度", "slopes"),
    ("植被密度", "vegetation"), ("小路密度", "roads"),
    ("水密度", "water"), ("公路密度", "highways"),
    ("悬崖密度", "cliffs"), ("连通性", "connectivity"),
)
STATUS = {
    "generate": "生成中", "render": "渲染中", "done": "完成",
    "warning": "待复核", "rejected": "审计拒绝", "failed": "失败", "cancelled": "已停止",
}
BG, PANEL, INPUT, CANVAS = "#1b2127", "#242d35", "#303b45", "#151b20"
TEXT, MUTED, ACCENT = "#edf2f7", "#b4c1cc", "#228bde"


class MapReview:
    def __init__(self, root, image_library, photo_library):
        self.root = root
        self.images = image_library
        self.photos = photo_library
        self.events = queue.SimpleQueue()
        self.results = {}
        self.worker = None
        self.closing = False
        self.stop = threading.Event()
        self.preview = self.picture = self.picture_path = None
        self.resize_job = None
        self.total = 0
        self.destination = None

        defaults = MapSettings()
        self.controls = {name: tk.IntVar(value=getattr(defaults, name)) for _, name in SLIDERS}
        self.random_densities = {name: tk.BooleanVar(value=False) for _, name in SLIDERS}
        self.all_densities_random = tk.BooleanVar(value=False)
        self.density_inputs = {}
        self.land = tk.StringVar(value="内陆")
        self.framework_render = tk.BooleanVar(value=True)
        self.width = tk.StringVar(value=str(defaults.width))
        self.height = tk.StringVar(value=str(defaults.height))
        self.tech = tk.BooleanVar(value=defaults.tech)
        self.players = tk.StringVar(value=str(defaults.players))
        self.starting_area = tk.StringVar(value=str(defaults.starting_area))
        self.seed = tk.StringVar(value=str(secrets.randbits(32)))
        self.random = tk.BooleanVar(value=True)
        self.count = tk.StringVar(value="5")
        self.cores = os.cpu_count() or 1
        self.workers = tk.StringVar(value=str(min(4, self.cores)))
        self.output = tk.StringVar(value=str(ROOT / "MapGenerator/Release/MapReview"))
        self.progress_text = tk.StringVar(value="就绪")
        self.selection_text = tk.StringVar()
        self.density_text = tk.StringVar()
        self.build_ui()
        self.set_seed_mode()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(80, self.poll)

    def build_ui(self):
        self.root.title("地图生成审查")
        self.root.geometry("1240x790")
        self.root.minsize(1040, 710)
        self.root.configure(background=BG)
        self.root.option_add("*Font", ("Microsoft YaHei UI", 10))
        style = ttk.Style(self.root)
        style.theme_use("clam")
        style.configure(".", background=PANEL, foreground=TEXT, fieldbackground=INPUT,
                        bordercolor=INPUT, lightcolor=INPUT, darkcolor=INPUT, arrowcolor=TEXT)
        style.configure("Base.TFrame", background=BG)
        style.configure("Title.TLabel", font=("Microsoft YaHei UI", 15, "bold"))
        style.configure("Secondary.TLabel", foreground=MUTED)
        style.configure("TButton", background=INPUT, padding=(9, 5))
        style.map("TButton", background=[("active", "#3a4956")], foreground=[("disabled", "#8493a1")])
        style.configure("Run.TButton", background=ACCENT, bordercolor=ACCENT, foreground="#ffffff")
        style.map("Run.TButton", background=[("disabled", INPUT), ("active", "#1379c9")])
        style.configure("TEntry", insertcolor=TEXT, padding=4)
        style.configure("TSpinbox", insertcolor=TEXT, padding=4)
        style.configure("TCombobox", padding=4, selectbackground=INPUT, selectforeground=TEXT)
        style.map("TCombobox", fieldbackground=[("readonly", INPUT)], foreground=[("readonly", TEXT)])
        self.scale_thumb = tk.PhotoImage(width=12, height=18)
        self.scale_thumb.put(ACCENT, to=(0, 0, 12, 18))
        style.element_create("Review.Scale.slider", "image", self.scale_thumb)
        style.layout("Review.Horizontal.TScale", [
            ("Horizontal.Scale.trough", {"sticky": "ew", "children": [
                ("Review.Scale.slider", {"side": "left"}),
            ]}),
        ])
        style.configure("Review.Horizontal.TScale", troughcolor=INPUT)
        style.configure("Horizontal.TProgressbar", background=ACCENT, troughcolor=INPUT, thickness=7)
        style.configure("Treeview", background=CANVAS, fieldbackground=CANVAS, foreground=TEXT, rowheight=27)
        style.configure("Treeview.Heading", background=INPUT, foreground=TEXT, padding=5)
        style.map("Treeview", background=[("selected", "#204f78")])

        layout = ttk.Frame(self.root, padding=14, style="Base.TFrame")
        layout.pack(fill="both", expand=True)
        layout.columnconfigure(1, weight=1)
        layout.rowconfigure(0, weight=1)
        form = ttk.Frame(layout, padding=16)
        form.grid(row=0, column=0, sticky="ns", padx=(0, 12))
        form.columnconfigure(1, weight=1)
        ttk.Label(form, text="整图生成", style="Title.TLabel").grid(row=0, columnspan=4, sticky="w", pady=(0, 10))

        ttk.Label(form, text="地形类型").grid(row=1, column=0, sticky="w")
        ttk.Combobox(form, textvariable=self.land, values=list(LAND_TYPES), state="readonly", width=16).grid(
            row=1, column=1, columnspan=3, sticky="ew", pady=3)
        ttk.Label(form, text="地图宽 × 高").grid(row=2, column=0, sticky="w")
        extent = ttk.Frame(form)
        extent.grid(row=2, column=1, columnspan=3, sticky="w", pady=3)
        ttk.Spinbox(extent, textvariable=self.width, from_=8, to=486, width=5).pack(side="left")
        ttk.Label(extent, text="×").pack(side="left", padx=5)
        ttk.Spinbox(extent, textvariable=self.height, from_=13, to=252, width=5).pack(side="left")

        ttk.Label(form, text="种子").grid(row=3, column=0, sticky="w")
        self.seed_entry = ttk.Entry(form, textvariable=self.seed, width=14)
        self.seed_entry.grid(row=3, column=1, sticky="ew", pady=3)
        ttk.Button(form, text="换种子", command=self.roll_seed).grid(row=3, column=2, columnspan=2, padx=(6, 0), pady=3)
        ttk.Checkbutton(form, text="随机种子", variable=self.random, command=self.set_seed_mode).grid(row=4, column=0, sticky="w")
        self.count_entry = ttk.Spinbox(form, textvariable=self.count, from_=1, to=999, width=5)
        self.count_entry.grid(row=4, column=1, sticky="w", pady=3)
        ttk.Label(form, text="张").grid(row=4, column=2, sticky="w", padx=(6, 0))
        ttk.Label(form, text="并行进程").grid(row=5, column=0, sticky="w")
        ttk.Spinbox(form, textvariable=self.workers, from_=1, to=self.cores, width=5).grid(row=5, column=1, sticky="w", pady=3)
        ttk.Label(form, text=f"{self.cores} 逻辑核", style="Secondary.TLabel").grid(row=5, column=2, columnspan=2, padx=(6, 0))
        ttk.Separator(form).grid(row=6, columnspan=4, sticky="ew", pady=10)

        ttk.Label(form, text="玩家数").grid(row=7, column=0, sticky="w")
        ttk.Combobox(form, textvariable=self.players, values=tuple(range(9)),
                     width=4, state="readonly").grid(row=7, column=1, sticky="w", pady=3)
        ttk.Label(form, text="出生区格数").grid(row=8, column=0, sticky="w")
        ttk.Entry(form, textvariable=self.starting_area, width=8).grid(row=8, column=1, sticky="w", pady=3)

        for row, (label, name) in enumerate(SLIDERS, 9):
            value = self.controls[name]
            ttk.Label(form, text=label).grid(row=row, column=0, sticky="w", padx=(0, 12))
            slider = ttk.Scale(form, from_=0, to=100, variable=value, length=135, style="Review.Horizontal.TScale",
                               command=lambda position, var=value: var.set(round(float(position))))
            slider.grid(row=row, column=1, sticky="ew", pady=6)
            number = ttk.Spinbox(form, from_=0, to=100, textvariable=value, width=4)
            number.grid(row=row, column=2, padx=(7, 0), pady=2)
            ttk.Checkbutton(form, text="随机", variable=self.random_densities[name], command=self.set_density_mode).grid(
                row=row, column=3, padx=(7, 0), sticky="w")
            self.density_inputs[name] = (slider, number)
        settings_row = 9 + len(SLIDERS)
        ttk.Checkbutton(form, text="科技建筑", variable=self.tech).grid(
            row=settings_row, column=0, sticky="w", pady=(7, 4))
        ttk.Checkbutton(form, text="使用框架模式", variable=self.framework_render).grid(
            row=settings_row, column=1, sticky="w", pady=(7, 4))
        ttk.Checkbutton(form, text="全部密度随机", variable=self.all_densities_random, command=self.set_all_density_modes).grid(
            row=settings_row, column=2, columnspan=2, sticky="w", pady=(7, 4))
        ttk.Separator(form).grid(row=settings_row + 1, columnspan=4, sticky="ew", pady=10)
        ttk.Label(form, text="输出目录").grid(row=settings_row + 2, column=0, sticky="w")
        ttk.Entry(form, textvariable=self.output, width=17).grid(row=settings_row + 2, column=1, sticky="ew")
        ttk.Button(form, text="浏览…", command=self.browse).grid(row=settings_row + 2, column=2, columnspan=2, padx=(6, 0))
        self.run_button = ttk.Button(form, text="生成并渲染", style="Run.TButton", command=self.start)
        self.run_button.grid(row=settings_row + 3, columnspan=2, sticky="ew", pady=(13, 0), padx=(0, 6))
        self.stop_button = ttk.Button(form, text="停止", command=self.cancel, state="disabled")
        self.stop_button.grid(row=settings_row + 3, column=2, columnspan=2, sticky="ew", pady=(13, 0))

        review = ttk.Frame(layout, padding=14)
        review.grid(row=0, column=1, sticky="nsew")
        review.columnconfigure(0, weight=1)
        review.rowconfigure(5, weight=1)
        header = ttk.Frame(review)
        header.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        ttk.Label(header, text="成图审查", style="Title.TLabel").pack(side="left")
        ttk.Button(header, text="打开批次目录", command=self.open_batch).pack(side="right")
        self.progress = ttk.Progressbar(review, mode="determinate")
        self.progress.grid(row=1, column=0, sticky="ew")
        ttk.Label(review, textvariable=self.progress_text, style="Secondary.TLabel").grid(row=2, column=0, sticky="w", pady=(4, 7))

        listing = ttk.Frame(review)
        listing.grid(row=3, column=0, sticky="ew")
        self.table = ttk.Treeview(listing, columns=("seed", "state", "seconds", "info"), show="headings", height=4)
        for name, label, width in (("seed", "种子", 115), ("state", "状态", 78), ("seconds", "生成耗时", 84), ("info", "结果", 274)):
            self.table.heading(name, text=label)
            self.table.column(name, width=width, minwidth=66, stretch=name == "info")
        self.table.tag_configure("done", foreground="#9ddeb2")
        self.table.tag_configure("warning", foreground="#ffcc7a")
        self.table.tag_configure("rejected", foreground="#ffad98")
        self.table.tag_configure("failed", foreground="#ffad98")
        scrollbar = ttk.Scrollbar(listing, orient="vertical", command=self.table.yview)
        self.table.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y")
        self.table.pack(side="left", fill="both", expand=True)
        self.table.bind("<<TreeviewSelect>>", self.select_map)
        self.table.bind("<Double-1>", lambda _: self.open_result("image"))

        ttk.Label(review, textvariable=self.density_text, style="Secondary.TLabel", wraplength=610).grid(
            row=4, column=0, sticky="ew", pady=(5, 0))
        self.canvas = tk.Canvas(review, background=CANVAS, highlightthickness=1, highlightbackground=INPUT)
        self.canvas.grid(row=5, column=0, sticky="nsew", pady=8)
        self.canvas.bind("<Configure>", self.schedule_preview)
        actions = ttk.Frame(review)
        actions.grid(row=6, column=0, sticky="ew")
        self.copy_seed_button = ttk.Button(actions, text="复制种子", command=self.copy_seed, state="disabled")
        self.copy_seed_button.pack(side="left", padx=(0, 6))
        ttk.Button(actions, text="打开渲染图", command=lambda: self.open_result("image")).pack(side="left", padx=(0, 6))
        ttk.Button(actions, text="打开地图目录", command=lambda: self.open_result("folder")).pack(side="left")
        ttk.Label(actions, textvariable=self.selection_text, style="Secondary.TLabel").pack(side="right")

    def set_seed_mode(self):
        self.seed_entry.configure(state="disabled" if self.random.get() else "normal")
        self.count_entry.configure(state="normal" if self.random.get() else "disabled")

    def set_all_density_modes(self):
        for flag in self.random_densities.values():
            flag.set(self.all_densities_random.get())
        self.set_density_mode()

    def set_density_mode(self):
        for name, inputs in self.density_inputs.items():
            state = "disabled" if self.random_densities[name].get() else "!disabled"
            for widget in inputs:
                widget.state([state])
        self.all_densities_random.set(all(flag.get() for flag in self.random_densities.values()))

    def roll_seed(self):
        self.random.set(False)
        self.seed.set(str(secrets.randbits(32)))
        self.set_seed_mode()

    def browse(self):
        path = filedialog.askdirectory(initialdir=self.output.get(), mustexist=True, parent=self.root)
        if path:
            self.output.set(path)

    def start(self):
        try:
            width, height = int(self.width.get()), int(self.height.get())
            if not (8 <= width <= 486 and 13 <= height <= 252 and width + 2 * height <= 512):
                raise ValueError("宽至少 8，高至少 13，宽加两倍高度最多 512。")
            random_fields = tuple(name for name, flag in self.random_densities.items() if flag.get())
            controls = {name: value.get() for name, value in self.controls.items() if name not in random_fields}
            if not all(0 <= value <= 100 for value in controls.values()):
                raise ValueError("密度、连通性和坡度须为 0 到 100。")
            settings = MapSettings(width=width, height=height, land=LAND_TYPES[self.land.get()],
                                   tech=self.tech.get(), players=int(self.players.get()),
                                   starting_area=int(self.starting_area.get()), **controls)
            workers = int(self.workers.get())
            if not 1 <= workers <= self.cores:
                raise ValueError(f"并行进程须为 1 到 {self.cores}。")
            if self.random.get():
                count = int(self.count.get())
                if not 1 <= count <= 999:
                    raise ValueError("出图张数须为 1 到 999。")
                seeds = {}
                while len(seeds) < count:
                    seeds.setdefault(secrets.randbits(32), None)
                seeds = list(seeds)
            else:
                seed = int(self.seed.get())
                if not 0 <= seed <= 0xffffffff:
                    raise ValueError("种子须为 0 到 4294967295。")
                seeds = [seed]
            if not self.output.get().strip():
                raise ValueError("请填写输出目录。")
            output = Path(self.output.get().strip()).expanduser().resolve()
            render_mode = "framework" if self.framework_render.get() else "normal"
        except (ValueError, tk.TclError, OSError) as error:
            messagebox.showerror("参数无效", str(error), parent=self.root)
            return

        self.destination = None
        self.total = len(seeds)
        self.results.clear()
        self.stop.clear()
        self.table.delete(*self.table.get_children())
        for index, seed in enumerate(seeds):
            self.table.insert("", "end", iid=str(index), values=(seed, "排队", "—", ""))
        self.select_map()
        self.progress.configure(maximum=self.total, value=0)
        self.progress_text.set("准备生成器…")
        self.run_button.configure(state="disabled")
        self.stop_button.configure(state="normal")
        self.worker = threading.Thread(target=self.work, args=(settings, seeds, workers, output, random_fields, render_mode))
        self.worker.start()

    def work(self, settings, seeds, workers, output, random_fields, render_mode):
        def emit(index, phase, detail, result=None):
            self.events.put((index, phase, detail, result))

        try:
            run_batch(settings, seeds, workers, output, emit, self.stop, random_fields=random_fields,
                      render_mode=render_mode)
        except Exception as error:
            emit(None, "error", str(error))
        finally:
            emit(None, "finished", "")

    def poll(self):
        while True:
            try:
                index, phase, detail, result = self.events.get_nowait()
            except queue.Empty:
                break
            if phase == "error":
                self.progress_text.set("批次中断")
                if not self.closing:
                    messagebox.showerror("批次中断", detail, parent=self.root)
            elif phase == "finished":
                self.worker = None
                self.run_button.configure(state="normal")
                self.stop_button.configure(state="disabled")
            elif phase == "build":
                self.progress_text.set("准备生成器…")
            elif phase == "batch":
                self.destination = Path(detail)
            elif result is not None:
                self.results[index] = result
                self.destination = result.folder.parent
                seconds = f"{result.generation_ms / 1000:.1f} 秒" if result.generation_ms is not None else "—"
                self.table.item(str(index), values=(result.seed, STATUS[phase], seconds, detail), tags=(phase,))
                self.progress.configure(value=len(self.results))
                ready = sum(row.status == "done" for row in self.results.values())
                review = sum(row.status == "warning" for row in self.results.values())
                self.progress_text.set(f"已处理 {len(self.results)} / {self.total} 张 · 完成 {ready} 张 · 待复核 {review} 张")
                if result.image and not self.table.selection():
                    self.table.selection_set(str(index))
                    self.table.focus(str(index))
                    self.table.see(str(index))
                if self.table.selection() == (str(index),):
                    self.select_map()
            elif index is not None:
                self.table.set(str(index), "state", STATUS[phase])
        if self.closing and self.worker is None:
            self.root.destroy()
        else:
            self.root.after(80, self.poll)

    def selected(self):
        selection = self.table.selection()
        return self.results.get(int(selection[0])) if selection else None

    def select_map(self, _event=None):
        row = self.selected()
        self.copy_seed_button.configure(state="normal" if self.table.selection() else "disabled")
        self.selection_text.set(f"种子 {row.seed}" if row else "")
        self.density_text.set(" · ".join(f"{label} {getattr(row.settings, name)}" for label, name in SLIDERS) if row else "")
        image = row.image if row else None
        if image != self.picture_path:
            self.picture = None
            self.picture_path = image
            if image:
                try:
                    with self.images.open(image) as source:
                        self.picture = source.convert("RGB")
                except OSError as error:
                    self.selection_text.set(f"读取渲染失败 · {error}")
        self.schedule_preview()

    def schedule_preview(self, _event=None):
        if self.resize_job is not None:
            self.root.after_cancel(self.resize_job)
        self.resize_job = self.root.after(65, self.draw_preview)

    def draw_preview(self):
        self.resize_job = None
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        self.canvas.delete("all")
        self.preview = None
        if self.picture and width > 16 and height > 16:
            image = self.picture.copy()
            image.thumbnail((width - 16, height - 16), self.images.Resampling.LANCZOS)
            self.preview = self.photos.PhotoImage(image)
            self.canvas.create_image(width // 2, height // 2, image=self.preview)
        else:
            row = self.selected()
            message = row.detail if row and row.status in ("rejected", "failed") else "成图后在此查看渲染"
            self.canvas.create_text(width // 2, height // 2, text=message, fill=MUTED, width=max(1, width - 32))

    def copy_seed(self):
        selection = self.table.selection()
        if selection:
            seed = str(self.table.set(selection[0], "seed"))
            self.root.clipboard_clear()
            self.root.clipboard_append(seed)
            self.selection_text.set(f"已复制种子 {seed}")

    def open_path(self, path):
        if path and path.exists():
            try:
                os.startfile(path)
            except OSError as error:
                messagebox.showerror("打开失败", str(error), parent=self.root)

    def open_batch(self):
        self.open_path(self.destination or Path(self.output.get()))

    def open_result(self, field):
        row = self.selected()
        if row:
            self.open_path(getattr(row, field))

    def cancel(self):
        self.stop.set()
        self.stop_button.configure(state="disabled")
        self.progress_text.set("正在停止…")

    def close(self):
        if self.worker is None:
            self.root.destroy()
            return
        self.closing = True
        self.cancel()
        self.root.withdraw()


def main():
    root = tk.Tk()
    try:
        from PIL import Image, ImageTk
    except ImportError:
        root.withdraw()
        messagebox.showerror("缺少 Pillow", "地图渲染需要当前 Python 环境中的 Pillow。", parent=root)
        root.destroy()
        return
    MapReview(root, Image, ImageTk)
    root.mainloop()


if __name__ == "__main__":
    main()
