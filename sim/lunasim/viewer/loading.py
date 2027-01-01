"""What covers the window while an arena is made: the step it is at, and a bar."""

import tkinter as tk

from .. import progress
from .theme import BG, FAMILY, GOLD, LINE, MUTED, TEAL

BAR_W, BAR_H = 420, 6


class Loading(tk.Canvas):
    """A context manager: up while its body builds an arena. first is whether that is
    the first one of this window, which takes longer.

    All of it is drawn on one canvas, without handling events: the keys and timers of
    the run underneath must not act on an arena that is half made."""

    def __init__(self, window, first):
        super().__init__(window, bg=BG, highlightthickness=0)
        self.window, self.first = window, first

    def __enter__(self):
        self.place(x=0, y=0, relwidth=1, relheight=1)
        self.tk.call('raise', self._w)  # a canvas's own lift is for its items
        if self.first:
            self.window.update()  # nothing runs yet, and the window may still be opening
        self.window.update_idletasks()
        middle, y = self.winfo_width() / 2, self.winfo_height() / 2
        self.left, self.top = middle - BAR_W / 2, y + 14
        self.create_text(middle, y - 46, text='LUNASIM', fill=GOLD, font=(FAMILY, 20, 'bold'))
        self.words = self.create_text(middle, y - 8, fill=MUTED, font=(FAMILY, 11))
        ends = self.left, self.top, self.left + BAR_W, self.top + BAR_H
        self.create_rectangle(*ends, fill=LINE, outline='')
        self.bar = self.create_rectangle(*ends, fill=TEAL, outline='')
        self.show(next(iter(progress.STEPS)))
        self.listening = progress.heard_by(self.show)
        self.listening.__enter__()
        return self

    def __exit__(self, *error):
        self.listening.__exit__(*error)
        self.destroy()

    def show(self, step):
        """The step that begins, and how much is done."""
        length = BAR_W * progress.share_done(step, self.first)
        self.itemconfig(self.words, text=progress.STEPS[step][0])
        self.coords(self.bar, self.left, self.top, self.left + length, self.top + BAR_H)
        self.window.update_idletasks()
