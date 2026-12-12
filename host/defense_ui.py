"""Anthropic-inspired precision instrument console for the STM32 ball-plate controller."""

import csv
from datetime import datetime
from pathlib import Path
from tkinter import font as tkfont
from tkinter import ttk
from time import monotonic
from uuid import uuid4

try:
    from PIL import Image, ImageDraw, ImageTk
except ImportError:  # pragma: no cover - graceful stdlib fallback
    Image = ImageDraw = ImageTk = None

import routes


# Anthropic studio palette: unified warm surfaces separated by whisper hairlines
STUDIO = '#FAF9F5'           # Primary left canvas (warm ivory alabaster)
SIDEBAR = '#F2F0E8'          # Full-height right inspector (warm oatmeal linen)
TRAY = '#E6E2D8'             # Recessed segmented-control well
ELEVATED = '#FFFFFF'         # Active segmented pill & clean input interior
BUTTON_BG = '#FAF9F5'        # Calm tactile secondary pill surface
BUTTON_HOVER = '#EAE6DC'     # Soft warm stone hover state
HAIRLINE = '#E4E0D6'         # Whisper architectural divider
BORDER = '#D6D1C5'           # Soft pill & input hairline outline
BORDER_STRONG = '#C2BCAE'    # Subtle emphasis border

INK = '#141413'              # Anthropic deep warm charcoal ink
INK_SOFT = '#33312C'         # Crisp secondary text
MUTED = '#5B564D'            # Sharp high-contrast captions & units
FAINT = '#767065'            # Readable hints & axis ticks (no blurry pale gray)
DISABLED_BG = '#ECE8DF'      # Quiet disabled pill fill
DISABLED_FG = '#958F84'      # Disabled label ink

# Signature Anthropic terracotta (strictly reserved for primary action & active run)
TERRACOTTA = '#C96442'
TERRACOTTA_HOVER = '#B55535'
TERRACOTTA_LIGHT = '#D97757'

# Sculpted matte dark optical aperture (camera viewport)
APERTURE_BG = '#171614'
APERTURE_BAR = '#1E1D1B'
APERTURE_RULE = '#2E2C28'
APERTURE_INK = '#F5F3EC'
APERTURE_MUTED = '#9E988D'

# Precision optical & telemetry signals (harmonized with OpenCV video overlay)
BALL_GREEN = '#1D724E'       # Actual ball coordinate & waveform curve
BALL_BRIGHT = '#5CE08B'      # OpenCV green ball circle legend dot
TARGET_CLAY = '#C96442'      # Target coordinate & waveform curve
TARGET_BRIGHT = '#FFB432'    # OpenCV amber target cross legend mark
GUIDE_BRIGHT = '#73B9D7'     # OpenCV planned route legend stroke

HOLD_GREEN = '#226B4D'
WARN_AMBER = '#C46E24'

DANGER = '#B3342B'
DANGER_BG = '#F9EAE8'
DANGER_BORDER = '#E2B4AE'
DANGER_HOVER = '#F3D6D2'

MODES = {'click': '定点', 'circle': '圆', 'eight': '八字', 'u': '手绘'}
MODE_TITLES = {'click': '定点控制', 'circle': '圆周轨迹', 'eight': '八字轨迹', 'u': '手绘轨迹'}
INSTRUCTIONS = {
    'click': '启动后点击画面设目标，或使用下方预设点。',
    'circle': '球在板心稳住后启动，沿圆周一圈并自动回中。',
    'eight': '球在板心稳住后启动，沿宽 16.4 cm 大八字运行。',
    'u': '在画面灰圈内拖画一笔，松手确认后启动。',
}


def _hex_to_rgba(color, alpha=255):
    color = color.lstrip('#')
    return (int(color[0:2], 16), int(color[2:4], 16), int(color[4:6], 16), alpha)


def _pick_font(available, candidates, fallback):
    for name in candidates:
        if name in available:
            return name
    return fallback


class Console:
    draw_radius = routes.PLAN_RADIUS

    def __init__(self, app, controller_module):
        self.app = app
        self.controller_module = controller_module
        self.root = app.root
        self.selected = 'click'
        self.draft = []
        self.drawing = False
        self.scope = None
        self.request = None
        self.preset = None
        self.mode_buttons = {}
        self._gain_bindings = []
        self._images = []
        self._resolve_fonts()
        app.overlay = app.preview_image = app.display_rect = None
        self.make_styles()
        self.build()

    def _resolve_fonts(self):
        try:
            avail = set(tkfont.families(self.root))
        except Exception:
            avail = set()
        # Anthropic-inspired triad:
        #   1) Display / Editorial Serif: Noto Serif SC + Newsreader
        #   2) UI Humanist Geometric Sans: Instrument Sans (crisp YaHei fallback for CJK in GDI)
        #   3) Precision Monospace: JetBrains Mono
        self.f_serif = _pick_font(
            avail,
            ('Noto Serif SC SemiBold', 'STZhongsong', 'Noto Serif SC Medium', 'STSong'),
            'Microsoft YaHei UI',
        )
        self.f_editorial = _pick_font(
            avail,
            ('Newsreader Medium', 'Newsreader', 'Source Serif 4', 'Georgia'),
            self.f_serif,
        )
        self.f_sans = _pick_font(
            avail,
            ('Instrument Sans', 'Figtree', 'Microsoft YaHei UI'),
            'Microsoft YaHei UI',
        )
        self.f_sans_med = _pick_font(
            avail,
            ('Instrument Sans Medium', 'Instrument Sans', 'Microsoft YaHei UI'),
            'Microsoft YaHei UI',
        )
        self.f_mono = _pick_font(
            avail,
            ('JetBrains Mono', 'Cascadia Mono', 'Consolas'),
            'Consolas',
        )
        self.f_mono_med = _pick_font(
            avail,
            ('JetBrains Mono Medium', 'Cascadia Mono SemiBold', 'Consolas'),
            'Consolas',
        )
        self._serif_needs_bold = self.f_serif == 'Microsoft YaHei UI'
        self._mono_med_needs_bold = self.f_mono_med == 'Consolas'

    def _font(self, role, size):
        if role == 'serif':
            return (self.f_serif, size, 'bold' if self._serif_needs_bold else 'normal')
        if role == 'editorial':
            return (self.f_editorial, size, 'normal')
        if role == 'editorial_italic':
            base = 'Newsreader' if self.f_editorial.startswith('Newsreader') else self.f_editorial
            return (base, size, 'italic')
        if role == 'sans_bold':
            return (self.f_sans, size, 'bold')
        if role == 'sans_med':
            return (self.f_sans_med, size, 'normal')
        if role == 'mono_med':
            return (self.f_mono_med, size, 'bold' if self._mono_med_needs_bold else 'normal')
        if role == 'mono':
            return (self.f_mono, size, 'normal')
        return (self.f_sans, size, 'normal')

    # ── 4x Supersampled Anti-Aliased Pillow UI Surface Generators ─────────
    def _keep(self, photo):
        self._images.append(photo)
        bucket = getattr(self.root, '_anthropic_ui_imgs', None)
        if bucket is None:
            bucket = []
            self.root._anthropic_ui_imgs = bucket
        bucket.append(photo)
        return photo

    def _rounded_patch(self, w, h, radius, fill, outer, outline=None, stroke=1):
        """Render a 4x supersampled rounded-rectangle PhotoImage for 9-slice ttk widgets."""
        s = 4
        img = Image.new('RGBA', (w * s, h * s), _hex_to_rgba(outer))
        draw = ImageDraw.Draw(img)
        pad = (s // 2) if outline else 0
        box = (pad, pad, w * s - 1 - pad, h * s - 1 - pad)
        draw.rounded_rectangle(
            box,
            radius=radius * s,
            fill=_hex_to_rgba(fill),
            outline=_hex_to_rgba(outline) if outline else None,
            width=stroke * s if outline else 0,
        )
        small = img.resize((w, h), Image.Resampling.LANCZOS).convert('RGB')
        return self._keep(ImageTk.PhotoImage(small, master=self.root))

    def _corner_mask(self, radius, outer, inner, corner):
        """Render a 4x supersampled corner cap so containers have silky rounded corners."""
        s = 4
        size = radius + 1
        img = Image.new('RGBA', (size * s, size * s), _hex_to_rgba(outer))
        draw = ImageDraw.Draw(img)
        big = size * 4
        if corner == 'nw':
            box = (0, 0, big * s, big * s)
        elif corner == 'ne':
            box = ((size - big) * s, 0, size * s, big * s)
        elif corner == 'sw':
            box = (0, (size - big) * s, big * s, size * s)
        else:  # se
            box = ((size - big) * s, (size - big) * s, size * s, size * s)
        draw.rounded_rectangle(box, radius=radius * s, fill=_hex_to_rgba(inner))
        small = img.resize((size, size), Image.Resampling.LANCZOS).convert('RGB')
        return self._keep(ImageTk.PhotoImage(small, master=self.root))

    def _slider_assets(self):
        """Render a sleek 4px rounded rail + 18px circular tactile knob for P/D faders."""
        s = 4
        tw, th = 28, 18
        t_img = Image.new('RGBA', (tw * s, th * s), _hex_to_rgba(SIDEBAR))
        td = ImageDraw.Draw(t_img)
        ry = (th - 4) // 2
        td.rounded_rectangle(
            (2 * s, ry * s, (tw - 2) * s, (ry + 4) * s),
            radius=2 * s,
            fill=_hex_to_rgba('#DDD8CC'),
        )
        trough = self._keep(
            ImageTk.PhotoImage(t_img.resize((tw, th), Image.Resampling.LANCZOS).convert('RGB'), master=self.root)
        )

        def knob(ring_color, core_fill, pip_color):
            ks = 18
            k_img = Image.new('RGBA', (ks * s, ks * s), (0, 0, 0, 0))
            kd = ImageDraw.Draw(k_img)
            kd.ellipse((2 * s, 3 * s, (ks - 2) * s, (ks - 1) * s), fill=(20, 20, 19, 32))
            kd.ellipse(
                (1.5 * s, 1.5 * s, (ks - 1.5) * s, (ks - 1.5) * s),
                fill=_hex_to_rgba(core_fill),
                outline=_hex_to_rgba(ring_color),
                width=int(1.8 * s),
            )
            c = ks * s / 2
            pr = 2.1 * s
            kd.ellipse((c - pr, c - pr, c + pr, c + pr), fill=_hex_to_rgba(pip_color))
            return self._keep(ImageTk.PhotoImage(k_img.resize((ks, ks), Image.Resampling.LANCZOS), master=self.root))

        knob_idle = knob(TERRACOTTA, ELEVATED, TERRACOTTA)
        knob_active = knob(TERRACOTTA_HOVER, TERRACOTTA, ELEVATED)
        return trough, knob_idle, knob_active

    def _register_rounded_button(
        self, style, name, *, radius, outer, bg, fg, border, hover_bg, press_bg,
        disabled_bg=DISABLED_BG, disabled_fg=DISABLED_FG, disabled_border=HAIRLINE,
        padding=(9, 4), font_role='sans_med', font_size=10, hover_fg=None, patch_h=26,
    ):
        btn_style = f'{name}.TButton'
        elem = f'Anthropic.{name}.btn'
        if Image is not None and elem not in style.element_names():
            w = max(36, radius * 2 + 12)
            h = max(patch_h, radius * 2 + 6)
            img_norm = self._rounded_patch(w, h, radius, bg, outer, outline=border)
            img_hov = self._rounded_patch(w, h, radius, hover_bg, outer, outline=border)
            img_prs = self._rounded_patch(w, h, radius, press_bg, outer, outline=border)
            img_dis = self._rounded_patch(w, h, radius, disabled_bg, outer, outline=disabled_border)
            img_foc = self._rounded_patch(w, h, radius, bg, outer, outline=TERRACOTTA_LIGHT)
            b = radius + 2
            style.element_create(
                elem,
                'image',
                img_norm,
                ('disabled', img_dis),
                ('pressed', img_prs),
                ('active', img_hov),
                ('focus', img_foc),
                border=(b, b, b, b),
                sticky='nsew',
            )
        if Image is not None:
            style.layout(
                btn_style,
                [
                    (
                        elem,
                        {
                            'sticky': 'nsew',
                            'children': [
                                (
                                    'Button.padding',
                                    {
                                        'sticky': 'nsew',
                                        'children': [('Button.label', {'sticky': 'nsew'})],
                                    },
                                )
                            ],
                        },
                    )
                ],
            )
        style.configure(
            btn_style,
            font=self._font(font_role, font_size),
            padding=padding,
            relief='flat',
            borderwidth=0,
            background=bg,
            foreground=fg,
            anchor='center',
        )
        fg_map = [('disabled', disabled_fg)]
        if hover_fg:
            fg_map.append(('active', hover_fg))
        style.map(btn_style, foreground=fg_map)

    def make_styles(self):
        style = ttk.Style(self.root)
        style.theme_use('clam')

        # Rounded segmented tray container on SIDEBAR (#F2F0E8) — zero corner-cap overlap
        tray_elem = 'Anthropic.Tray.bg'
        if Image is not None and tray_elem not in style.element_names():
            t_img = self._rounded_patch(48, 48, 11, TRAY, SIDEBAR)
            style.element_create(tray_elem, 'image', t_img, border=(13, 13, 13, 13), sticky='nsew')
        if Image is not None:
            style.layout('Tray.TFrame', [(tray_elem, {'sticky': 'nsew'})])
        style.configure('Tray.TFrame', background=TRAY)

        # Segmented mode buttons inside warm-stone tray (#E6E2D8, concentric r=7 inside r=11 tray)
        self._register_rounded_button(
            style, 'Mode', radius=7, outer=TRAY,
            bg=TRAY, fg='#4A463E', border=None,
            hover_bg='#DDD8CC', press_bg='#D5D0C3',
            padding=(8, 4), font_role='sans', font_size=10, hover_fg=INK, patch_h=24,
        )
        self._register_rounded_button(
            style, 'Selected', radius=7, outer=TRAY,
            bg=ELEVATED, fg=INK, border='#DBD6CA',
            hover_bg=ELEVATED, press_bg='#F7F5EE',
            padding=(8, 4), font_role='sans_bold', font_size=10, patch_h=24,
        )

        # Primary terracotta CTA & refined crimson stop pill on SIDEBAR (#F2F0E8)
        self._register_rounded_button(
            style, 'Launch', radius=8, outer=SIDEBAR,
            bg=TERRACOTTA, fg=ELEVATED, border=TERRACOTTA,
            hover_bg=TERRACOTTA_HOVER, press_bg='#9E472B',
            disabled_bg='#E5E1D7', disabled_fg='#948E83', disabled_border='#DCD7CC',
            padding=(10, 5), font_role='sans_bold', font_size=10, patch_h=26,
        )
        self._register_rounded_button(
            style, 'Stop', radius=8, outer=SIDEBAR,
            bg=DANGER_BG, fg=DANGER, border=DANGER_BORDER,
            hover_bg=DANGER_HOVER, press_bg='#ECC5C0',
            padding=(10, 5), font_role='sans_bold', font_size=10, patch_h=26,
        )

        # Calm tactile secondary buttons on SIDEBAR (#F2F0E8)
        self._register_rounded_button(
            style, 'Console', radius=7, outer=SIDEBAR,
            bg=BUTTON_BG, fg=INK, border=BORDER,
            hover_bg=BUTTON_HOVER, press_bg='#DFDAD0',
            disabled_bg='#ECE9E0', disabled_fg=DISABLED_FG, disabled_border='#E1DDD3',
            padding=(8, 4), font_role='sans_med', font_size=10, hover_fg=INK, patch_h=24,
        )

        # Sleek export pill on STUDIO (#FAF9F5)
        self._register_rounded_button(
            style, 'Export', radius=8, outer=STUDIO,
            bg=SIDEBAR, fg=INK, border=BORDER,
            hover_bg='#E7E3D9', press_bg='#DDD8CC',
            disabled_bg='#F4F2EB', disabled_fg=DISABLED_FG, disabled_border=HAIRLINE,
            padding=(13, 4), font_role='sans_bold', font_size=10, patch_h=24,
        )

        # Rounded status capsule labels on STUDIO (#FAF9F5)
        for tag, bg_c, bd_c, fg_c in (
            ('Idle', '#ECE9E0', '#DDD8CC', INK_SOFT),
            ('Run', TERRACOTTA, TERRACOTTA, ELEVATED),
            ('Hold', HOLD_GREEN, HOLD_GREEN, ELEVATED),
        ):
            lname = f'Stage{tag}.TLabel'
            elem = f'Anthropic.Stage{tag}.pill'
            if Image is not None and elem not in style.element_names():
                p_img = self._rounded_patch(44, 24, 11, bg_c, STUDIO, outline=bd_c)
                style.element_create(elem, 'image', p_img, border=(12, 5, 12, 5), sticky='nsew')
            if Image is not None:
                style.layout(
                    lname,
                    [(elem, {'sticky': 'nsew', 'children': [('Label.label', {'sticky': 'nsew'})]})],
                )
            style.configure(
                lname,
                font=self._font('sans_bold', 10),
                foreground=fg_c,
                background=bg_c,
                padding=(12, 3),
                anchor='center',
            )

        # Rounded Entry fields on SIDEBAR (#F2F0E8)
        entry_elem = 'Anthropic.Entry.field'
        if Image is not None and entry_elem not in style.element_names():
            e_norm = self._rounded_patch(44, 26, 7, ELEVATED, SIDEBAR, outline=BORDER)
            e_foc = self._rounded_patch(44, 26, 7, ELEVATED, SIDEBAR, outline=TERRACOTTA)
            style.element_create(
                entry_elem, 'image', e_norm, ('focus', e_foc), border=(9, 7, 9, 7), sticky='nsew'
            )
        if Image is not None:
            style.layout(
                'Console.TEntry',
                [
                    (
                        entry_elem,
                        {
                            'sticky': 'nsew',
                            'children': [
                                (
                                    'Entry.padding',
                                    {
                                        'sticky': 'nsew',
                                        'children': [('Entry.textarea', {'sticky': 'nsew'})],
                                    },
                                )
                            ],
                        },
                    )
                ],
            )
        style.configure(
            'Console.TEntry',
            fieldbackground=ELEVATED,
            foreground=INK,
            bordercolor=BORDER,
            padding=(9, 3),
            insertcolor=INK,
            selectbackground=TERRACOTTA,
            selectforeground=ELEVATED,
        )

        # Circular-knob precision fader: MUST end in `.trough` and `.slider` for ttk::scale!
        if Image is not None:
            try:
                if 'Anthropic.Horizontal.Scale.trough' not in style.element_names():
                    trough, k_idle, k_act = self._slider_assets()
                    style.element_create(
                        'Anthropic.Horizontal.Scale.trough',
                        'image',
                        trough,
                        border=(6, 0, 6, 0),
                        sticky='ew',
                    )
                    style.element_create(
                        'Anthropic.Horizontal.Scale.slider',
                        'image',
                        k_idle,
                        ('pressed', k_act),
                        ('active', k_act),
                        sticky='',
                    )
                style.layout(
                    'Console.Horizontal.TScale',
                    [
                        (
                            'Anthropic.Horizontal.Scale.trough',
                            {
                                'sticky': 'ew',
                                'children': [
                                    (
                                        'Anthropic.Horizontal.Scale.slider',
                                        {'side': 'left', 'sticky': ''},
                                    )
                                ],
                            },
                        )
                    ],
                )
                style.configure('Console.Horizontal.TScale', background=SIDEBAR, troughcolor=SIDEBAR)
                return
            except self.controller_module.tk.TclError:
                pass
        style.configure(
            'Console.Horizontal.TScale',
            background=SIDEBAR,
            troughcolor='#DDD8CC',
            bordercolor=BORDER,
            sliderlength=16,
            gripcount=0,
        )

    def label(self, parent, text='', *, size=10, color=INK, background=STUDIO,
              role='sans', variable=None, anchor='w', **options):
        return self.controller_module.tk.Label(
            parent,
            text=text,
            textvariable=variable,
            fg=color,
            bg=background,
            font=self._font(role, size),
            anchor=anchor,
            **options,
        )

    def button(self, parent, text, command, style='Console'):
        return ttk.Button(
            parent, text=text, command=command, style=f'{style}.TButton', cursor='hand2'
        )

    def _add_rounded_corners(self, widget, radius, outer, inner, corners):
        if Image is None:
            return
        anchors = {
            'nw': dict(x=0, y=0, anchor='nw'),
            'ne': dict(relx=1.0, y=0, anchor='ne'),
            'sw': dict(x=0, rely=1.0, anchor='sw'),
            'se': dict(relx=1.0, rely=1.0, anchor='se'),
        }
        for corner in corners:
            photo = self._corner_mask(radius, outer, inner, corner)
            cap = self.controller_module.tk.Label(widget, image=photo, bd=0, highlightthickness=0, bg=outer)
            cap.place(**anchors[corner])
            cap.lift()

    def build(self):
        tk, app, root = self.controller_module.tk, self.app, self.root
        root.configure(bg=STUDIO)
        screen_w, screen_h = root.winfo_screenwidth(), root.winfo_screenheight()
        width = min(1480, screen_w - 42)
        height = min(875, screen_h - 84)
        root.geometry(f'{width}x{height}')
        root.minsize(min(1080, width), min(600, height))
        root.columnconfigure(0, weight=1)
        root.columnconfigure(1, weight=0)
        root.columnconfigure(2, weight=0)
        root.rowconfigure(0, weight=1)

        # ══════════════════════════════════════════════════════════════════
        # LEFT PRIMARY STUDIO CANVAS (#FAF9F5 — Continuous, Full Height)
        # ══════════════════════════════════════════════════════════════════
        studio = tk.Frame(root, bg=STUDIO, padx=22, pady=12)
        studio.grid(row=0, column=0, sticky='nsew')
        studio.columnconfigure(0, weight=1)
        studio.rowconfigure(1, weight=1)

        # 1. Serene Editorial Title & Status Row
        header = tk.Frame(studio, bg=STUDIO)
        header.grid(row=0, column=0, sticky='ew', pady=(0, 9))
        header.columnconfigure(1, weight=1)

        brand = tk.Frame(header, bg=STUDIO)
        brand.grid(row=0, column=0, sticky='w')
        dot_c = tk.Canvas(brand, width=10, height=22, bg=STUDIO, highlightthickness=0)
        dot_c.pack(side='left', padx=(0, 9))
        dot_c.create_oval(1, 7, 9, 15, fill=TERRACOTTA, outline='')

        self.label(
            brand, '板球控制台', size=17, role='serif', color=INK, background=STUDIO
        ).pack(side='left')
        self.label(
            brand, 'STM32', size=11, role='editorial_italic', color=MUTED, background=STUDIO
        ).pack(side='left', padx=(12, 0), pady=(3, 0))
        self.label(
            brand, '· 视觉闭环', size=10, role='sans', color=MUTED, background=STUDIO
        ).pack(side='left', padx=(5, 0), pady=(3, 0))

        links = tk.Frame(header, bg=STUDIO)
        links.grid(row=0, column=2, sticky='e')
        self.stage_label = ttk.Label(links, text='○  待机', style='StageIdle.TLabel')
        self.stage_label.pack(side='left', padx=(0, 14))

        self._cam_dot = self.label(links, '●', size=9, color=FAINT, background=STUDIO)
        self._cam_dot.pack(side='left', padx=(0, 4))
        self.camera_badge = self.label(links, '相机等待', size=10, color=MUTED, background=STUDIO)
        self.camera_badge.pack(side='left', padx=(0, 14))

        self._ser_dot = self.label(links, '●', size=9, color=FAINT, background=STUDIO)
        self._ser_dot.pack(side='left', padx=(0, 4))
        self.serial_badge = self.label(links, '串口未连接', size=10, color=MUTED, background=STUDIO)
        self.serial_badge.pack(side='left')

        # 2. Sculpted Rounded Dark Optical Aperture (Camera + Trajectory Hero)
        aperture = tk.Frame(studio, bg=APERTURE_BG)
        aperture.grid(row=1, column=0, sticky='nsew')
        aperture.columnconfigure(0, weight=1)
        aperture.rowconfigure(1, weight=1)

        video_bar = tk.Frame(aperture, bg=APERTURE_BAR)
        video_bar.grid(row=0, column=0, sticky='ew')
        video_bar.columnconfigure(0, weight=1)

        bar_inner = tk.Frame(video_bar, bg=APERTURE_BAR, padx=16, pady=7)
        bar_inner.grid(row=0, column=0, sticky='ew')
        bar_inner.columnconfigure(1, weight=1)

        self.stage_mode_label = self.label(
            bar_inner, MODE_TITLES[self.selected], size=11, role='sans_bold',
            color=APERTURE_INK, background=APERTURE_BAR,
        )
        self.stage_mode_label.grid(row=0, column=0, sticky='w')
        self.stage_cue_label = self.label(
            bar_inner, '', size=10, role='sans', color=TERRACOTTA_LIGHT, background=APERTURE_BAR
        )
        self.stage_cue_label.grid(row=0, column=1, sticky='w', padx=(12, 10))

        legend = tk.Frame(bar_inner, bg=APERTURE_BAR)
        legend.grid(row=0, column=2, sticky='e')
        for idx, (glyph, gcolor, name) in enumerate((
            ('●', BALL_BRIGHT, '球心'),
            ('＋', TARGET_BRIGHT, '目标'),
            ('━', GUIDE_BRIGHT, '路线'),
        )):
            self.label(
                legend, glyph, size=9, role='sans_bold', color=gcolor, background=APERTURE_BAR
            ).pack(side='left', padx=(14 if idx else 0, 4))
            self.label(
                legend, name, size=10, color=APERTURE_INK if idx < 2 else APERTURE_MUTED,
                background=APERTURE_BAR,
            ).pack(side='left')

        tk.Frame(video_bar, height=1, bg=APERTURE_RULE).grid(row=1, column=0, sticky='ew')
        self._add_rounded_corners(video_bar, 11, STUDIO, APERTURE_BAR, ('nw', 'ne'))

        app.view = tk.Canvas(aperture, bg=APERTURE_BG, highlightthickness=0, width=640, height=260)
        app.view.grid(row=1, column=0, sticky='nsew')
        app.view.bind('<Configure>', self.video_empty)
        app.view.bind('<ButtonPress-1>', self.pointer_down)
        app.view.bind('<B1-Motion>', self.pointer_move)
        app.view.bind('<ButtonRelease-1>', self.pointer_up)

        bottom_bezel = tk.Frame(aperture, bg=APERTURE_BG, height=11)
        bottom_bezel.grid(row=2, column=0, sticky='ew')
        bottom_bezel.grid_propagate(False)
        self._add_rounded_corners(bottom_bezel, 11, STUDIO, APERTURE_BG, ('sw', 'se'))

        # 3. Open Editorial Telemetry Bar (Directly on #FAF9F5 — zero card soup)
        strip = tk.Frame(studio, bg=STUDIO)
        strip.grid(row=2, column=0, sticky='ew', pady=(10, 0))
        strip.columnconfigure(0, weight=1)

        metrics_bar = tk.Frame(strip, bg=STUDIO)
        metrics_bar.grid(row=0, column=0, sticky='ew', padx=(0, 14))

        self.metric_values = {}
        metric_specs = (
            ('ball', '球心 mm', '—', BALL_GREEN, 3),
            ('target', '目标 mm', '—', TARGET_CLAY, 3),
            ('error', '误差', '—', INK, 2),
            ('speed', '球速', '—', INK, 2),
            ('pose', '舵角 °', '—', INK, 4),
        )
        col = 0
        for index, (key, title, initial, color, weight) in enumerate(metric_specs):
            if index:
                tk.Frame(metrics_bar, width=1, bg=HAIRLINE).grid(
                    row=0, column=col, sticky='ns', padx=(0, 12), pady=3
                )
                col += 1
            cell = tk.Frame(metrics_bar, bg=STUDIO)
            cell.grid(row=0, column=col, sticky='ew', padx=(0, 10))
            metrics_bar.columnconfigure(col, weight=weight)
            self.label(cell, title, size=9, color=MUTED, background=STUDIO).pack(anchor='w')
            val = self.label(
                cell, initial, size=12, role='mono_med', color=color, background=STUDIO
            )
            val.pack(anchor='w', pady=(1, 0))
            self.metric_values[key] = val
            col += 1

        # Backward-compatible attribute reference
        self.readouts = self.metric_values['ball']

        self.export_button = self.button(strip, '导出 CSV', self.export, 'Export')
        self.export_button.grid(row=0, column=1, sticky='e')

        tk.Frame(studio, height=1, bg=HAIRLINE).grid(row=3, column=0, sticky='ew', pady=(7, 4))

        # 4. Editorial Open-Axis Dual Sparkline Oscilloscope (Directly on #FAF9F5)
        app.plot = tk.Canvas(studio, bg=STUDIO, height=94, highlightthickness=0)
        app.plot.grid(row=4, column=0, sticky='ew')
        app.plot.bind('<Configure>', lambda _e: self.plot())

        # 5. Quiet Integrated Status Line
        footer = tk.Frame(studio, bg=STUDIO)
        footer.grid(row=5, column=0, sticky='ew', pady=(6, 0))
        footer.columnconfigure(1, weight=1)
        self.label(footer, '—', size=9, color=TERRACOTTA, background=STUDIO).grid(
            row=0, column=0, sticky='w', padx=(0, 6)
        )
        self.status_label = self.label(
            footer, variable=app.status, size=10, color=INK_SOFT, background=STUDIO
        )
        self.status_label.grid(row=0, column=1, sticky='w')
        self.label(
            footer, 'F7 定点  ·  F6 自动联测  ·  Esc 停止', size=9, color=FAINT,
            background=STUDIO, anchor='e',
        ).grid(row=0, column=2, sticky='e', padx=(12, 0))

        # ══════════════════════════════════════════════════════════════════
        # SINGLE WHISPER ARCHITECTURAL HAIRLINE DIVIDER
        # ══════════════════════════════════════════════════════════════════
        tk.Frame(root, width=1, bg=HAIRLINE).grid(row=0, column=1, sticky='ns')

        # ══════════════════════════════════════════════════════════════════
        # RIGHT FULL-HEIGHT CONTROL INSPECTOR (#F2F0E8 — Claude Sidebar)
        # ══════════════════════════════════════════════════════════════════
        rail = tk.Frame(root, bg=SIDEBAR, padx=20, pady=14)
        rail.grid(row=0, column=2, sticky='nsew')
        rail.grid_columnconfigure((0, 1), weight=1, uniform='rail', minsize=132)
        rail.rowconfigure(16, weight=1)

        # Section 1: Unified Segmented Mode Tray & Execution
        mode_head = tk.Frame(rail, bg=SIDEBAR)
        mode_head.grid(row=0, column=0, columnspan=2, sticky='ew', pady=(0, 6))
        self.label(mode_head, '演示模式', size=10, role='sans_bold', color=INK, background=SIDEBAR).pack(side='left')
        self.label(mode_head, 'F7 定点', size=9, color=FAINT, background=SIDEBAR).pack(side='right')

        # Concentric 9-slice rounded tray (outer r=11 wrapping 4px pad + r=7 buttons)
        tray = ttk.Frame(rail, style='Tray.TFrame', padding=4)
        tray.grid(row=1, column=0, columnspan=2, sticky='ew')
        tray.grid_columnconfigure((0, 1), weight=1, uniform='tray')
        for index, (key, text) in enumerate(MODES.items()):
            btn = self.button(tray, text, lambda key=key: self.select_mode(key), 'Mode')
            btn.grid(
                row=index // 2,
                column=index % 2,
                sticky='ew',
                padx=(0, 2) if index % 2 == 0 else (2, 0),
                pady=(0, 3) if index < 2 else (1, 0),
            )
            self.mode_buttons[key] = btn

        # Unboxed calm mode guidance (pure typography, zero boxed alert clutter)
        self.hint = self.label(
            rail, color=MUTED, background=SIDEBAR, size=9,
            wraplength=258, justify='left', height=2, anchor='nw',
        )
        self.hint.grid(row=2, column=0, columnspan=2, sticky='ew', pady=(7, 5))
        rail.bind('<Configure>', lambda e: self.hint.configure(wraplength=max(180, e.width - 42)))

        # Rock-steady contextual slot (zero vertical shift across all 4 modes)
        context = tk.Frame(rail, bg=SIDEBAR)
        context.grid(row=3, column=0, columnspan=2, sticky='ew', pady=(0, 7))
        context.grid_columnconfigure((0, 1), weight=1, uniform='context')
        self.right_button = self.button(context, '右上目标', lambda: self.preset_point([55, -51]))
        self.right_button.grid(row=0, column=0, sticky='ew', padx=(0, 4))
        self.center_button = self.button(context, '回板心', lambda: self.preset_point([0, 0]))
        self.center_button.grid(row=0, column=1, sticky='ew', padx=(4, 0))
        self.clear_button = self.button(context, '清空手绘笔迹', self.clear_stroke)
        self.clear_button.grid(row=0, column=0, columnspan=2, sticky='ew')
        btn_h = max(30, self.clear_button.winfo_reqheight())
        tk.Frame(context, bg=SIDEBAR, width=1, height=btn_h).grid(row=0, column=2, sticky='ns')

        app.start_button = self.button(rail, '启动定点', self.start_selected, 'Launch')
        app.start_button.grid(row=4, column=0, sticky='ew', padx=(0, 4))
        self.button(
            rail, '停止 / Esc', lambda: app.park('已停止并回平'), 'Stop'
        ).grid(row=4, column=1, sticky='ew', padx=(4, 0))

        # Section 2: Level Trim & Four-Corner Calibration
        self.separator(rail, 5)
        self.heading(rail, '水平舵角与标定', 6)
        for column, name, value in ((0, 'X 轴 (°)', app.x), (1, 'Y 轴 (°)', app.y)):
            self.label(rail, name, size=9, color=MUTED, background=SIDEBAR).grid(
                row=7, column=column, sticky='w', pady=(0, 2)
            )
            entry = ttk.Entry(
                rail, textvariable=value, width=8, style='Console.TEntry', font=self._font('mono_med', 11)
            )
            entry.grid(
                row=8,
                column=column,
                sticky='ew',
                padx=(0, 4) if column == 0 else (4, 0),
            )
            entry.bind('<Return>', lambda _e: self.apply_level())
        self.level_button = self.button(rail, '应用水平角', self.apply_level)
        self.level_button.grid(row=9, column=0, sticky='ew', padx=(0, 4), pady=(7, 0))
        self.calibration_button = self.button(rail, '重选四角', self.calibrate)
        self.calibration_button.grid(row=9, column=1, sticky='ew', padx=(4, 0), pady=(7, 0))

        # Section 3: Live P/D Gain Tuning
        self.separator(rail, 10)
        self.heading(rail, '在线调参', 11)
        for row, label_text, value, minimum, maximum in (
            (12, 'P  推力', app.kp, 0.25, 0.65),
            (14, 'D  制动', app.kd, 0.00, 0.55),
        ):
            self.label(rail, label_text, size=10, color=INK_SOFT, background=SIDEBAR).grid(
                row=row, column=0, sticky='w', pady=(1, 0)
            )
            numeric = self.label(
                rail, role='mono_med', size=11, color=INK, background=SIDEBAR, anchor='e'
            )
            numeric.grid(row=row, column=1, sticky='e', pady=(1, 0))
            numeric.configure(text=f'{value.get():.2f}')
            self._gain_bindings.append((value, numeric))
            try:
                value.trace_add('write', lambda *_a, v=value, d=numeric: self._sync_gain(v, d))
            except AttributeError:
                pass
            slider = ttk.Scale(
                rail,
                variable=value,
                from_=minimum,
                to=maximum,
                style='Console.Horizontal.TScale',
                command=lambda v, dest=numeric: dest.configure(text=f'{float(v):.2f}'),
            )
            slider.grid(row=row + 1, column=0, columnspan=2, sticky='ew', pady=(2, 5))

        self.select_mode('click')

    @staticmethod
    def _sync_gain(var, dest):
        try:
            dest.configure(text=f'{float(var.get()):.2f}')
        except (ValueError, TypeError):
            pass

    def heading(self, parent, text, row):
        self.label(parent, text, size=10, role='sans_bold', color=INK, background=SIDEBAR).grid(
            row=row, column=0, columnspan=2, sticky='w', pady=(0, 5)
        )

    def separator(self, parent, row):
        self.controller_module.tk.Frame(parent, height=1, bg=HAIRLINE).grid(
            row=row, column=0, columnspan=2, sticky='ew', pady=(9, 8)
        )

    def bind_actions(self, request, preset, scope):
        self.request, self.preset, self.scope = request, preset, scope

    def select_mode(self, mode):
        if mode != self.selected:
            self.app.pending_demo = None
        self.selected = mode
        self.drawing = False
        for key, button in self.mode_buttons.items():
            button.configure(style='Selected.TButton' if key == mode else 'Mode.TButton')
        self.hint.configure(text=INSTRUCTIONS[mode])
        self.stage_mode_label.configure(text=MODE_TITLES[mode])
        self.app.start_button.configure(text=f'启动{MODES[mode]}')
        for widget in (self.right_button, self.center_button, self.clear_button):
            widget.grid_remove()
        if mode == 'click':
            self.right_button.grid()
            self.center_button.grid()
        elif mode == 'u':
            self.clear_button.grid()
        if not self.app.active or not getattr(self.app, 'filming', False):
            self.show_draft(mode == 'u')
        self._update_stage_cue()

    def _update_stage_cue(self):
        app = self.app
        filming = getattr(app, 'filming', False)
        stage = self.scope['STAGE'] if self.scope is not None else 'point'
        if app.picking is not None:
            idx = min(len(app.picking) + 1, 4)
            text, color = f'· 依次点选板面第 {idx}/4 角', TARGET_BRIGHT
        elif self.selected == 'u' and self.can_draw():
            if len(self.draft) > 1:
                text, color = f'· 笔迹已就绪 ({len(self.draft)} 点)', BALL_BRIGHT
            else:
                text, color = '· 在灰圈内按住鼠标直接拖画', TERRACOTTA_LIGHT
        elif app.active and filming and stage == 'click':
            text, color = '· 点击框内任意位置设目标', BALL_BRIGHT
        elif app.active and filming:
            text, color = '· 闭环跟踪中', TARGET_BRIGHT
        elif app.active:
            text, color = '· 板心稳定保持', BALL_BRIGHT
        else:
            text, color = '', APERTURE_MUTED
        self.stage_cue_label.configure(text=text, fg=color)
        interactive = (
            app.picking is not None
            or self.can_draw()
            or (self.selected == 'click' and app.active and filming and stage == 'click')
        )
        self.app.view.configure(cursor='crosshair' if interactive else '')

    def show_draft(self, show):
        if show:
            self.app.path = [self.controller_module.CENTER + point for point in self.draft]
            self.app.redrawn = True
        elif getattr(self.app, 'redrawn', False):
            self.app.path = []
            self.app.redrawn = False

    def start_selected(self):
        if self.request is not None:
            if self.selected == 'u' and len(self.draft) < 2:
                self.app.status.set('请先在相机画面的灰圈内拖画路线')
            else:
                self.request(self.selected)

    def preset_point(self, target):
        if self.preset is not None:
            self.preset(target)

    def stroke(self):
        if len(self.draft) < 2:
            raise ValueError('请先在相机画面的灰圈内拖画路线')
        return self.controller_module.np.asarray(self.draft)

    def clear_stroke(self):
        if not self.can_draw():
            return
        self.draft.clear()
        self.show_draft(True)
        self._update_stage_cue()
        self.app.status.set('笔迹已清空，可以重新画')

    def can_draw(self):
        app = self.app
        return (
            self.selected == 'u'
            and app.picking is None
            and not app.point_armed
            and not (app.active and getattr(app, 'filming', False))
        )

    def pointer_down(self, event):
        app = self.app
        if app.picking is not None or (
            self.selected == 'click'
            and self.scope is not None
            and self.scope['STAGE'] == 'click'
            and app.active
        ):
            app.click(event)
        elif self.can_draw():
            point = self.pointer_position(event)
            if point is not None:
                self.draft[:] = [point]
                self.drawing = True
                self.show_draft(True)
                self._update_stage_cue()

    def pointer_move(self, event):
        if self.drawing and self.can_draw():
            point = self.pointer_position(event)
            if point is not None and self.controller_module.np.linalg.norm(point - self.draft[-1]) > 3:
                self.draft.append(point)
                self.show_draft(True)

    def pointer_up(self, event):
        self.pointer_move(event)
        if self.drawing and len(self.draft) > 1:
            self.app.status.set('手绘路线已就绪 · 启动后按笔迹行走')
        self.drawing = False
        self._update_stage_cue()

    def pointer_position(self, event):
        app, controller_module = self.app, self.controller_module
        if app.display_rect is None or not hasattr(app, 'warp'):
            return None
        left, top, width, height = app.display_rect
        fraction = controller_module.np.array([(event.x - left) / width, (event.y - top) / height])
        if (fraction < 0).any() or (fraction > 1).any():
            return None
        point = controller_module.camera_to_board([fraction * app.frame_size], app.warp)[0]
        if (point < 0).any() or (point >= controller_module.BOARD).any():
            return None
        offset = point - controller_module.CENTER
        return offset * min(1.0, self.draw_radius / max(1.0, controller_module.np.linalg.norm(offset)))

    def apply_level(self):
        app = self.app
        if app.active or app.point_armed:
            app.status.set('收球并停止后可以应用水平角')
            return
        previous = app.level
        try:
            level = float(app.x.get()), float(app.y.get())
        except ValueError:
            app.status.set('请输入 X、Y 两轴的水平角')
            return
        if not (-32 <= level[0] <= 32 and -24 <= level[1] <= 24):
            app.status.set('水平角范围：X 为 ±32°，Y 为 ±24°')
            return
        app.level = level
        if not app.park(f'已应用水平角 · X {level[0]:g}° / Y {level[1]:g}°'):
            app.level = previous
            return
        self.controller_module.DEFAULT_LEVEL = level
        try:
            routes.save_calibration(level=level)
        except OSError as error:
            app.status.set(f'水平角已应用，配置保存失败 · {error.strerror or error}')

    def calibrate(self):
        if not self.app.active and not self.app.point_armed:
            self.app.pick_corners()

    def export(self):
        if not self.app.rows:
            self.app.status.set('完成一次走球后可导出实验数据')
            return
        folder = Path(__file__).with_name('results')
        path = folder / f'答辩记录-{datetime.now():%Y%m%d-%H%M%S}-{uuid4().hex[:4]}.csv'
        try:
            folder.mkdir(exist_ok=True)
            with path.open('x', encoding='utf-8-sig', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(self.controller_module.CSV_FIELDS)
                writer.writerows(self.app.rows)
        except OSError as error:
            self.app.status.set(f'导出失败 · {error.strerror or error}')
        else:
            self.app.status.set(f'已导出至 results / {path.name}')

    def video_empty(self, event):
        canvas = self.app.view
        canvas.delete('placeholder')
        if self.app.overlay is not None:
            return
        cx, cy = event.width / 2, event.height / 2
        span = min(event.width, event.height) * 0.26
        if span < 30:
            return
        canvas.create_rectangle(
            cx - span, cy - span, cx + span, cy + span,
            outline='#2F2D29', width=1, tags='placeholder',
        )
        arm = max(12, span * 0.16)
        for sx in (-1, 1):
            for sy in (-1, 1):
                x0, y0 = cx + sx * span, cy + sy * span
                canvas.create_line(x0, y0, x0 - sx * arm, y0, fill=TERRACOTTA_LIGHT, width=2, tags='placeholder')
                canvas.create_line(x0, y0, x0, y0 - sy * arm, fill=TERRACOTTA_LIGHT, width=2, tags='placeholder')
        r = span * 0.54
        canvas.create_oval(
            cx - r, cy - r, cx + r, cy + r,
            outline='#2B2925', dash=(4, 6), width=1, tags='placeholder',
        )
        canvas.create_line(cx - span * 0.85, cy, cx + span * 0.85, cy, fill='#272522', dash=(3, 6), tags='placeholder')
        canvas.create_line(cx, cy - span * 0.85, cx, cy + span * 0.85, fill='#272522', dash=(3, 6), tags='placeholder')
        canvas.create_line(cx - 8, cy, cx + 8, cy, fill=TARGET_BRIGHT, width=2, tags='placeholder')
        canvas.create_line(cx, cy - 8, cx, cy + 8, fill=TARGET_BRIGHT, width=2, tags='placeholder')
        canvas.create_text(
            cx, cy + span + 24,
            text='等待外接摄像头画面',
            fill=APERTURE_INK,
            font=self._font('sans_bold', 11),
            tags='placeholder',
        )
        canvas.create_text(
            cx, cy + span + 46,
            text='接入后将实时叠加板面四角、球心与目标位置',
            fill=APERTURE_MUTED,
            font=self._font('sans', 9),
            tags='placeholder',
        )

    def refresh(self):
        app = self.app
        now = monotonic()
        if app.overlay is not None:
            app.view.delete('placeholder')

        image = app.last_frame > 0 and now - app.last_frame < 0.4
        serial = app.link is not None
        replied = serial and now - app.last_reply_at < 0.5

        self._cam_dot.configure(fg=BALL_GREEN if image else FAINT)
        self.camera_badge.configure(
            text='相机在线' if image else '相机等待',
            fg=INK_SOFT if image else MUTED,
        )
        if replied:
            self._ser_dot.configure(fg=BALL_GREEN)
            self.serial_badge.configure(text=f'{app.link.port} 在线', fg=INK_SOFT)
        elif serial:
            self._ser_dot.configure(fg=WARN_AMBER)
            self.serial_badge.configure(text=f'{app.link.port} 等待回传', fg=WARN_AMBER)
        else:
            self._ser_dot.configure(fg=FAINT)
            self.serial_badge.configure(text='串口未连接', fg=MUTED)

        # High-visibility telemetry metrics
        ball = app.ball if now - app.last_seen < 0.2 else None
        if ball is None:
            self.metric_values['ball'].configure(text='—', fg=DISABLED_FG)
        else:
            rel_ball = ball - self.controller_module.CENTER
            self.metric_values['ball'].configure(
                text=f'{rel_ball[0]:+.0f} / {rel_ball[1]:+.0f}', fg=BALL_GREEN
            )

        target = getattr(app, 'setpoint', None) if app.active else None
        if target is None:
            target = getattr(app, 'goal', None)
        if target is None:
            self.metric_values['target'].configure(text='—', fg=DISABLED_FG)
        else:
            rel_target = target - self.controller_module.CENTER
            self.metric_values['target'].configure(
                text=f'{rel_target[0]:+.0f} / {rel_target[1]:+.0f}', fg=TARGET_CLAY
            )

        if ball is not None and target is not None:
            err = float(self.controller_module.np.linalg.norm(ball - target))
            self.metric_values['error'].configure(
                text=f'{err:.1f} mm', fg=BALL_GREEN if err <= 5.0 else INK
            )
        else:
            self.metric_values['error'].configure(text='—', fg=DISABLED_FG)

        if ball is None or now - app.last_velocity_at > 0.2:
            self.metric_values['speed'].configure(text='—', fg=DISABLED_FG)
        else:
            spd = float(self.controller_module.np.linalg.norm(app.velocity))
            self.metric_values['speed'].configure(text=f'{spd:.0f} mm/s', fg=INK)

        pose = app.angles if replied else None
        if pose is None:
            self.metric_values['pose'].configure(text='—', fg=DISABLED_FG)
        else:
            self.metric_values['pose'].configure(
                text=f'{pose[0]:+.1f} / {pose[1]:+.1f}', fg=INK
            )

        # Run-state capsule badge
        filming = getattr(app, 'filming', False)
        stage = self.scope['STAGE'] if self.scope is not None else 'point'
        current = MODES.get(stage, '定点')
        if app.active and filming:
            self.stage_label.configure(text=f'●  {current}运行中', style='StageRun.TLabel')
            self.stage_mode_label.configure(text=MODE_TITLES.get(stage, current))
        elif app.active:
            self.stage_label.configure(text='●  板心保持', style='StageHold.TLabel')
            self.stage_mode_label.configure(text=MODE_TITLES[self.selected])
        else:
            self.stage_label.configure(text='○  待机', style='StageIdle.TLabel')
            self.stage_mode_label.configure(text=MODE_TITLES[self.selected])

        self._update_stage_cue()

        # Sync P/D numeric readouts even if modified programmatically after build
        for var, dest in self._gain_bindings:
            self._sync_gain(var, dest)

        start_locked = (
            app.point_armed
            or app.picking is not None
            or not replied
            or not image
            or (app.active and filming and (stage != 'click' or self.selected == 'click'))
        )
        app.start_button.state(['disabled' if start_locked else '!disabled'])
        for button in (self.level_button, self.calibration_button):
            button.state(['disabled' if app.active or app.point_armed else '!disabled'])
        for button in (self.right_button, self.center_button):
            button.state(['!disabled' if app.active and stage == 'click' and filming else 'disabled'])
        self.clear_button.state(['!disabled' if self.can_draw() and self.draft else 'disabled'])
        self.export_button.state(['!disabled' if app.rows else 'disabled'])
        self.plot()

    def plot(self):
        canvas = self.app.plot
        canvas.delete('data')
        width, height = canvas.winfo_width(), canvas.winfo_height()
        if width < 140 or height < 44:
            return

        rows = self.app.rows[-260:]
        end = float(rows[-1][0]) if rows else 0.0
        start = max(0.0, end - 8.0)
        rows = [row for row in rows if row[0] >= start]

        mid = width / 2
        canvas.create_line(mid, 6, mid, height - 4, fill=HAIRLINE, tags='data')

        for axis in range(2):
            panel_left = 0 if axis == 0 else mid + 18
            panel_right = mid - 18 if axis == 0 else width
            plot_left = panel_left + 32
            plot_right = panel_right - 2
            top = 22
            bottom = height - 6
            if plot_right - plot_left < 40 or bottom - top < 22:
                continue
            baseline = (top + bottom) / 2

            canvas.create_text(
                panel_left, 9, anchor='w',
                text=f'{"XY"[axis]} 位置 (mm)',
                fill=INK_SOFT, font=self._font('sans_bold', 9), tags='data',
            )
            if axis == 0:
                t_id = canvas.create_text(
                    plot_right, 9, anchor='e', text='目标', fill=MUTED, font=self._font('sans', 9), tags='data'
                )
                tx0 = canvas.bbox(t_id)[0]
                canvas.create_line(tx0 - 15, 9, tx0 - 4, 9, fill=TARGET_CLAY, width=2, tags='data')
                a_id = canvas.create_text(
                    tx0 - 24, 9, anchor='e', text='实际', fill=MUTED, font=self._font('sans', 9), tags='data'
                )
                ax0 = canvas.bbox(a_id)[0]
                canvas.create_line(ax0 - 15, 9, ax0 - 4, 9, fill=BALL_GREEN, width=2.4, tags='data')
            else:
                canvas.create_text(
                    plot_right, 9, anchor='e',
                    text='最近 8 秒', fill=FAINT, font=self._font('sans', 9), tags='data',
                )

            for value in (-80, 0, 80):
                y = baseline - value * (bottom - top) / 200
                if value == 0:
                    canvas.create_line(plot_left, y, plot_right, y, fill='#CFC9BC', tags='data')
                else:
                    canvas.create_line(
                        plot_left, y, plot_right, y, fill='#EAE6DC', dash=(2, 4), tags='data'
                    )
                label_txt = f'{value:+d}' if value else '0'
                canvas.create_text(
                    plot_left - 6, y, anchor='e', text=label_txt,
                    fill=FAINT, font=self._font('mono', 8), tags='data',
                )

            if not rows:
                hint_id = canvas.create_text(
                    (plot_left + plot_right) / 2, baseline,
                    text='等待实时采样波形',
                    fill=FAINT, font=self._font('sans', 9), tags='data',
                )
                bx0, by0, bx1, by1 = canvas.bbox(hint_id)
                mask_id = canvas.create_rectangle(
                    bx0 - 10, by0 - 1, bx1 + 10, by1 + 1,
                    fill=STUDIO, outline='', tags='data',
                )
                canvas.tag_lower(mask_id, hint_id)
                continue

            span_x = plot_right - plot_left - 4
            for column, color, stroke_w in ((4 + axis, TARGET_CLAY, 1.9), (2 + axis, BALL_GREEN, 2.3)):
                points = []
                last_xy = None
                for row in rows:
                    value = row[column]
                    if value == '' or not self.controller_module.np.isfinite(value):
                        if len(points) > 2:
                            canvas.create_line(
                                *points, fill=color, width=stroke_w,
                                capstyle='round', joinstyle='round', tags='data',
                            )
                        points = []
                        continue
                    x = plot_right - 2 - min(8.0, end - row[0]) * span_x / 8.0
                    y = baseline - min(100.0, max(-100.0, float(value))) * (bottom - top) / 200
                    points.extend((x, y))
                    last_xy = (x, y)
                if len(points) > 2:
                    canvas.create_line(
                        *points, fill=color, width=stroke_w,
                        capstyle='round', joinstyle='round', tags='data',
                    )
                if last_xy is not None:
                    lx, ly = last_xy
                    r = 3.2 if column < 4 else 2.4
                    canvas.create_oval(
                        lx - r, ly - r, lx + r, ly + r,
                        fill=color, outline=STUDIO, width=1.2, tags='data',
                    )
