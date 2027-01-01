"""The live window's colours, fonts and widgets."""

import tkinter as tk

from PIL import ImageFont

BG, PANEL, CARD = '#0b1119', '#121c27', '#182634'
LINE, BUTTON, HOVER = '#273849', '#22354a', '#2d465f'
INK, MUTED, FAINT = '#f2f6fa', '#9fb2c5', '#647a90'
TEAL, GOLD, RED = '#58e0cf', '#ffb96e', '#ff7a6e'
TONES = {'calm': TEAL, 'warm': GOLD, 'hot': RED}
FAMILY = 'DejaVu Sans'


def font(size, bold=False):
    """For drawing on images; widgets name a font tuple instead."""
    try:
        return ImageFont.truetype('DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf', size)
    except OSError:
        return ImageFont.load_default()


def rgb(color):
    return tuple(int(color[i : i + 2], 16) for i in (1, 3, 5))


def text(parent, words, color=INK, size=10, bold=False, **options):
    return tk.Label(
        parent,
        text=words,
        bg=parent['bg'],
        fg=color,
        font=(FAMILY, size, 'bold' if bold else 'normal'),
        **options,
    )


def redraw(widget):
    """Draw a widget and all it holds again. Some are drawn only once, and when a page moves
    them the screen may lose what it has: a black box, or garbled words."""
    width, height = widget.winfo_width(), widget.winfo_height()
    # A canvas draws only the part it is told of.
    widget.event_generate('<Expose>', x=0, y=0, width=width, height=height)
    for child in widget.winfo_children():
        redraw(child)


class Button(tk.Label):
    """A flat button that never takes the keyboard from the driving keys."""

    def __init__(self, parent, title, command, size=10, padx=10, pady=5, strong=False):
        super().__init__(
            parent,
            text=title,
            font=(FAMILY, size, 'bold' if strong else 'normal'),
            padx=padx,
            pady=pady,
            cursor='hand2',
        )
        self.command, self.strong, self.on = command, strong, False
        self.bind('<ButtonRelease-1>', self.click)
        self.bind('<Enter>', lambda e: self.paint(True))
        self.bind('<Leave>', lambda e: self.paint(False))
        self.paint()

    def click(self, event):
        if 0 <= event.x < self.winfo_width() and 0 <= event.y < self.winfo_height():
            self.command()

    def set(self, on):
        if on != self.on:
            self.on = on
            self.paint()

    def paint(self, hover=False):
        if self.on or self.strong:
            self.config(bg=GOLD if self.strong else TEAL, fg=BG)
        else:
            self.config(bg=HOVER if hover else BUTTON, fg=INK)


class Choice(tk.Frame):
    """Buttons of which one is on. options are (value, title) pairs."""

    def __init__(self, parent, options, value, command=None, size=10, columns=None):
        super().__init__(parent, bg=parent['bg'])
        self.command, self.buttons = command, {}
        for k, (key, title) in enumerate(options):
            button = Button(self, title, lambda key=key: self.pick(key), size)
            row, column = divmod(k, columns or len(options))
            button.grid(row=row, column=column, padx=(0, 2), pady=(0, 2), sticky='ew')
            self.buttons[key] = button
        self.set(value)

    def pick(self, key):
        if key == self.value:
            return
        self.set(key)
        if self.command:
            self.command(key)

    def set(self, value):
        self.value = value
        for key, button in self.buttons.items():
            button.set(key == value)


class Switch(tk.Frame):
    """An on/off setting with its name beside it."""

    def __init__(self, parent, title, on, command=None, size=10):
        super().__init__(parent, bg=parent['bg'], cursor='hand2')
        self.command = command
        self.knob = tk.Canvas(self, width=34, height=18, bg=parent['bg'], highlightthickness=0)
        self.knob.pack(side='left', padx=(0, 8))
        self.title = text(self, title, size=size)
        self.title.pack(side='left')
        for widget in (self, self.knob, self.title):
            widget.bind('<ButtonRelease-1>', lambda e: self.flip())
        self.set(on)

    def flip(self):
        self.set(not self.on)
        if self.command:
            self.command(self.on)

    def set(self, on):
        self.on = bool(on)
        self.knob.delete('all')
        color, x = (TEAL, 24) if self.on else (LINE, 10)
        self.knob.create_oval(1, 1, 17, 17, fill=color, outline=color)
        self.knob.create_oval(17, 1, 33, 17, fill=color, outline=color)
        self.knob.create_rectangle(9, 1, 25, 17, fill=color, outline=color)
        self.knob.create_oval(x - 6, 3, x + 6, 15, fill=INK, outline=INK)


class Entry(tk.Entry):
    """A short text field; read gives its number, or None when empty."""

    def __init__(self, parent, value='', width=7, command=None):
        super().__init__(
            parent,
            width=width,
            bg=BG,
            fg=INK,
            insertbackground=INK,
            relief='flat',
            font=(FAMILY, 10),
            highlightthickness=1,
            highlightbackground=LINE,
            highlightcolor=TEAL,
            justify='left',
        )
        self.write(value)
        if command:
            self.bind('<KeyRelease>', lambda e: command())

    def write(self, value):
        self.delete(0, 'end')
        if value is not None:
            self.insert(0, f'{value:g}' if isinstance(value, float) else str(value))

    def read(self, kind=float):
        words = self.get().strip()
        return kind(words) if words else None

    def mark(self, wrong):
        self.config(highlightbackground=RED if wrong else LINE)


class Menu(Button):
    """A button that drops down (title, command) items, made when it opens. The
    list is drawn in the window: a system menu would take the keyboard, and a
    click beside it would not close it on every desktop."""

    def __init__(self, parent, title, items, size=10):
        super().__init__(parent, title, self.toggle, size)
        self.items, self.size, self.list = items, size, None
        self.winfo_toplevel().bind('<ButtonPress>', self.pressed, add='+')

    def toggle(self):
        if not self.close():
            self.open()

    def open(self):
        window = self.winfo_toplevel()
        self.list = tk.Frame(window, bg=LINE)
        rows = tk.Frame(self.list, bg=BUTTON)
        rows.pack(padx=1, pady=1)
        for title, command in self.items():
            row = Button(rows, title, lambda command=command: self.pick(command), self.size)
            row.config(anchor='w')
            row.set(self.marked(title))
            row.pack(fill='x')
        self.list.update_idletasks()
        below = self.winfo_rooty() - window.winfo_rooty() + self.winfo_height() + 2
        # Above the button when there is no room below it.
        above = below - self.winfo_height() - 4 - self.list.winfo_reqheight()
        fits = below + self.list.winfo_reqheight() <= window.winfo_height() or above < 0
        self.list.place(x=self.winfo_rootx() - window.winfo_rootx(), y=below if fits else above)
        self.list.lift()

    def marked(self, _title):
        """Whether an item is the one in use."""
        return False

    def pick(self, command):
        self.close()
        command()

    def close(self):
        """Put the list away. Returns whether it was open."""
        shown, self.list = self.list, None
        if shown:
            shown.destroy()
        return shown is not None

    def pressed(self, event):
        """A click anywhere but on the list or the button closes it."""
        if self.list and event.widget is not self:
            if not str(event.widget).startswith(str(self.list)):
                self.close()


class Dropdown(Menu):
    """One of several options, shown on a button that drops down the rest. options are
    (value, title) pairs. command(value) follows a new choice."""

    def __init__(self, parent, options, value=None, command=None, size=10, width=30):
        self.options, self.chosen_command = list(options), command
        super().__init__(parent, '', self.choices, size)
        self.config(anchor='w', width=width, padx=8, pady=3)
        self.pick_value(value)

    def choices(self):
        return [(title, lambda value=value: self.choose(value)) for value, title in self.options]

    def marked(self, title):
        return title == self.titles.get(self.value)

    @property
    def titles(self):
        return dict(self.options)

    def choose(self, value):
        if value != self.value:
            self.pick_value(value)
            if self.chosen_command:
                self.chosen_command(value)

    def pick_value(self, value):
        """Show a value; one that isn't an option is shown as it is."""
        self.value = value
        self.config(text=f'▾  {self.titles.get(value, value)}')


class Tabs(tk.Frame):
    """Big buttons side by side, one of them on: (value, title, what it is)."""

    def __init__(self, parent, options, value, command):
        super().__init__(parent, bg=parent['bg'])
        self.command, self.tabs = command, {}
        for column, (key, title, about) in enumerate(options):
            tab = tk.Frame(self, bg=CARD, padx=16, pady=10, cursor='hand2')
            tab.grid(row=0, column=column, sticky='nsew', padx=(0, 10))
            self.columnconfigure(column, weight=1, uniform='tab')
            labels = text(tab, title, INK, 13, True), text(tab, about, MUTED, 9)
            for label in labels:
                label.config(anchor='w')
                label.pack(fill='x')
            for widget in (tab, *labels):
                widget.bind('<ButtonRelease-1>', lambda e, key=key: self.pick(key))
            self.tabs[key] = tab, *labels
        self.set(value)

    def pick(self, key):
        if key != self.value:
            self.set(key)
            self.command(key)

    def set(self, value):
        self.value = value
        for key, (tab, title, about) in self.tabs.items():
            on = key == value
            for widget in (tab, title, about):
                widget.config(bg=TEAL if on else CARD)
            title.config(fg=BG if on else INK)
            about.config(fg=BG if on else MUTED)


class Picks(tk.Frame):
    """Buttons of which any number is on: (value, title) pairs."""

    def __init__(self, parent, options, command=None, size=9, columns=4):
        super().__init__(parent, bg=parent['bg'])
        self.command, self.buttons = command, {}
        for k, (key, title) in enumerate(options):
            button = Button(self, title, lambda key=key: self.flip(key), size, 8, 3)
            row, column = divmod(k, columns)
            button.grid(row=row, column=column, padx=(0, 2), pady=(0, 2), sticky='ew')
            self.buttons[key] = button

    @property
    def values(self):
        return [key for key, button in self.buttons.items() if button.on]

    def flip(self, key):
        self.buttons[key].set(not self.buttons[key].on)
        if self.command:
            self.command()

    def set(self, values):
        for key, button in self.buttons.items():
            button.set(key in values)


class Scrolled(tk.Frame):
    """A page that the wheel moves when it is taller than the room it gets, with a bar
    at its side to show so. Fill body, then call listen."""

    BAR = 4

    def __init__(self, parent):
        super().__init__(parent, bg=parent['bg'])
        self.view = tk.Canvas(self, bg=parent['bg'], highlightthickness=0, yscrollincrement=30)
        self.view.pack(side='left', fill='both', expand=True)
        self.bar = tk.Canvas(self, width=self.BAR, bg=parent['bg'], highlightthickness=0)
        self.bar.pack(side='right', fill='y')
        self.body = tk.Frame(self.view, bg=parent['bg'])
        self.page = self.view.create_window(0, 0, window=self.body, anchor='nw')
        self.view.config(yscrollcommand=self.show_bar)
        self.body.bind('<Configure>', lambda e: self.measure(), add='+')
        self.view.bind('<Configure>', lambda e: self.measure(), add='+')

    def measure(self):
        width, height = self.view.winfo_width(), self.body.winfo_reqheight()
        self.view.itemconfig(self.page, width=width)
        self.view.config(scrollregion=(0, 0, width, height))
        if not self.is_long():
            self.view.yview_moveto(0)

    def is_long(self):
        return self.body.winfo_reqheight() > self.view.winfo_height()

    def show_bar(self, first, last):
        first, last, height = float(first), float(last), self.bar.winfo_height()
        self.bar.delete('all')
        if last - first < 1:
            ends = 0, first * height, self.BAR, last * height
            self.bar.create_rectangle(*ends, fill=HOVER, outline='')

    def listen(self, widget=None):
        """Let the wheel scroll over widget and all it holds."""
        widget = widget or self
        for kind in ('<MouseWheel>', '<Button-4>', '<Button-5>'):
            widget.bind(kind, self.scroll)
        for child in widget.winfo_children():
            self.listen(child)

    def scroll(self, event):
        if isinstance(event.widget, Menu):
            event.widget.close()
        if self.is_long():
            down = event.num == 5 or event.delta < 0
            self.view.yview_scroll(2 if down else -2, 'units')
        return 'break'
