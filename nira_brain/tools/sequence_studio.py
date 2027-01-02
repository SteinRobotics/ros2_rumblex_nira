"""Desktop sequence editor with source-linked, movement-only RViz playback."""
import os
from pathlib import Path
import signal
import subprocess
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

import yaml

from sequence_generator import preset
from sequence_generator_gui import ACCENT, BG, GOLD, StudioWidgets
from sequence_project import Project, mapping

CATALOG = Path(__file__).resolve().parents[1] / 'config' / 'sequences'
ERRORS = (ValueError, OSError, yaml.YAMLError, RecursionError, OverflowError)


def preview_command(project):
    try:
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        binary = Path(get_package_prefix('nira_brain')) / 'lib/nira_brain/sequence_preview'
        brain = Path(get_package_share_directory('nira_brain')) / 'config'
        anatomy = Path(get_package_share_directory('nira_description')) / 'config/nira/anatomy.yaml'
    except (ImportError, LookupError) as error:
        raise ValueError('Source ROS and install/local_setup.bash before opening Studio') from error
    return [str(binary), str(project.path), str(len(project.steps)), '--ros-args',
            '--params-file', str(anatomy), '--params-file', str(brain / 'gait.yaml'),
            '--params-file', str(brain / 'parameter.yaml')]


class Studio(StudioWidgets):
    def __init__(self, root, project):
        self.root = root
        root.title('Nira  ·  Sequence Studio')
        root.configure(bg=BG)
        root.geometry('1250x900')
        root.minsize(860, 550)
        self.text_size = tk.StringVar(value='18')
        self._style()
        self.status = tk.StringVar()
        self.progress = tk.StringVar(value='Movement preview  ·  Audio and system actions off')
        self.follow = tk.BooleanVar(value=True)
        self.player = self.rviz = self.active = None
        self._layout()
        self.replace(project)
        root.protocol('WM_DELETE_WINDOW', self.close)
        for key, command in (('s', self.save), ('o', self.open_file), ('n', self.new),
                             ('Return', self.apply), ('z', self.undo), ('y', self.redo)):
            root.bind('<Control-' + key + '>', lambda event, fn=command: (fn(), 'break')[1])
        root.bind('<F5>', lambda event: self.play())
        root.bind('<Escape>', lambda event: self.stop())

    def _layout(self):
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill='x')
        for label, fn in [('New', self.new), ('Open', self.open_file), ('Save', self.save),
                          ('↶', self.undo), ('↷', self.redo), ('RViz', self.open_rviz),
                          ('▶ Save + run', self.play), ('■ Stop', self.stop)]:
            ttk.Button(top, text=label, command=fn, width=len(label)+1,
                       style='Accent.TButton' if fn == self.play else 'TButton').pack(side='left', padx=2)
        size = ttk.Combobox(top, width=3, state='readonly', textvariable=self.text_size,
                            values=(14, 16, 18, 20, 22, 24))
        size.pack(side='right')
        size.bind('<<ComboboxSelected>>', self.resize_text)
        bar = ttk.Frame(self.root, padding=(12, 4))
        bar.pack(fill='x')
        ttk.Checkbutton(bar, text='Follow', variable=self.follow).pack(side='right')
        ttk.Label(bar, textvariable=self.progress, foreground=GOLD).pack(side='left')
        ttk.Label(self.root, textvariable=self.status, padding=8, anchor='w',
                  foreground=ACCENT).pack(side='bottom', fill='x')
        panes = ttk.Panedwindow(self.root, orient='horizontal')
        panes.pack(fill='both', expand=True, padx=8, pady=6)
        left = ttk.Panedwindow(panes, orient='vertical')
        right = ttk.Frame(panes)
        panes.add(left, weight=4)
        panes.add(right, weight=5)
        timeline = ttk.Frame(left)
        inspector = ttk.Frame(left)
        left.add(timeline, weight=3)
        left.add(inspector, weight=2)
        buttons = ttk.Frame(timeline, padding=(0, 5))
        buttons.pack(fill='x')
        for label, fn in [('+ Block', self.compose), ('Snippet ▾', self.snippets), ('Loop', self.wrap),
                          ('↑', lambda: self.change('up')), ('↓', lambda: self.change('down')),
                          ('Copy', lambda: self.change('duplicate')), ('−', lambda: self.change('delete'))]:
            ttk.Button(buttons, text=label, command=fn, width=len(label)).pack(side='left', padx=1)
        self.menu = tk.Menu(self.root, tearoff=False)
        self.menu.add_command(label='Include existing snippet…', command=self.include)
        self.menu.add_command(label='Extract selection to new snippet…', command=self.extract)
        self.tree = self.table(timeline, 'Sequence', 'Line', 64)
        self.tree.tag_configure('running', background=GOLD, foreground=BG)
        self.tree.bind('<<TreeviewSelect>>', self.select)
        self.tree.bind('<Button-1>', self.browse, add='+')
        self.fields_view = self.table(inspector, 'Parameter', 'Value  ·  edit ↵', 215)
        self.fields_view.bind('<Double-1>', self.edit_field)
        self.fields_view.bind('<Return>', self.edit_field)
        header = ttk.Frame(right, padding=5)
        header.pack(fill='x')
        ttk.Button(header, text='Apply YAML', command=self.apply).pack(side='right')
        self.file = ttk.Combobox(header, state='readonly', width=22)
        self.file.pack(side='left', expand=True, fill='x', padx=(0, 6))
        self.file.bind('<<ComboboxSelected>>', self.choose_file)
        self.source = self.text_widget(right, width=32, height=10)
        self.source.tag_configure('current', background='#254453')
        self.source.tag_configure('running', background=GOLD, foreground=BG)
        self.source.bind('<KeyPress>', self.typing)
        self.source.bind('<Control-z>', lambda event: (self.undo(), 'break')[1])
        self.source.bind('<Control-y>', lambda event: (self.redo(), 'break')[1])

    def table(self, parent, title, column, width):
        view = ttk.Treeview(parent, columns=('value',), height=5)
        view.heading('#0', text=title, anchor='w')
        view.column('#0', width=230)
        view.heading('value', text=column, anchor='w')
        view.column('value', width=width, stretch=False)
        scroll = ttk.Scrollbar(parent, command=view.yview)
        view.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        view.pack(fill='both', expand=True)
        return view

    def browse(self, event):
        if self.player:
            self.follow.set(False)

    def typing(self, event):
        if self.player and (event.char or event.keysym in ('Delete', 'BackSpace')):
            self.follow.set(False)

    def replace(self, project):
        self.stop()
        self.project = project
        self.history, self.future = [], []
        self.show(project.path)
        self.refresh()

    def refresh(self, key=None):
        p = self.project
        self.tree.delete(*self.tree.get_children())
        for ident, row in p.rows.items():
            self.tree.insert(row.parent, 'end', ident, text=row.label, values=(row.line,), open=True)
        self.paths = list(p.documents)
        self.file.configure(values=[os.path.relpath(f, p.path.parent) for f in self.paths])
        self.show(self.path if self.path in self.paths else p.path)
        key = key if key in p.rows else p.steps[0][0]
        self.tree.selection_set(key)
        self.tree.see(key)
        self.status.set(f'{p.path.name}   ·   {len(p.steps)} groups   ·   {len(p.dirty())} unsaved files')
        self.root.title('Nira  ·  ' + p.path.name + (' *' if p.dirty() else ''))
        if self.player:
            self.status.set('Editing next run  ·  Playback uses the version loaded at start')

    def show(self, path):
        self.path = path
        self.file.set(os.path.relpath(path, self.project.path.parent))
        self.source.delete('1.0', 'end')
        self.source.insert('1.0', self.project.files[path])
        self.source.edit_reset()

    def pending(self):
        return self.source.get('1.0', 'end-1c') != self.project.files[self.path]

    def choose_file(self, event):
        path = self.paths[self.file.current()]
        if self.pending():
            self.file.set(os.path.relpath(self.path, self.project.path.parent))
            self.status.set('Apply YAML first  ·  Ctrl+Enter')
            return
        if self.player:
            self.follow.set(False)
        self.show(path)

    def highlight(self, row, tag):
        if self.path != row.path:
            self.show(row.path)
        self.source.tag_remove(tag, '1.0', 'end')
        self.source.tag_add(tag, f'{row.line}.0', f'{row.last}.end')
        self.source.see(f'{row.line}.0')

    def select(self, event=None):
        keys = self.tree.selection()
        if not keys or self.pending():
            return
        row = self.project.rows[keys[0]]
        self.highlight(row, 'current')
        self.fields_view.delete(*self.fields_view.get_children())
        self.nodes = {}

        def add(node, title):
            if isinstance(node, yaml.MappingNode):
                for name, child in mapping(node).items():
                    add(child, (title + '.' if title else '') + name)
            elif isinstance(node, yaml.ScalarNode):
                raw = self.project.files[row.path][node.start_mark.index:node.end_mark.index]
                ident = self.fields_view.insert('', 'end', text=title, values=(raw,))
                self.nodes[ident] = (row.path, node, raw)
        add(row.node, '')
        if self.fields_view.get_children():
            self.fields_view.selection_set(self.fields_view.get_children()[0])

    def edit_field(self, event):
        selection = self.fields_view.selection()
        if not selection or self.pending():
            return
        if self.player:
            self.follow.set(False)
        ident = selection[0]
        path, node, raw = self.nodes[ident]
        value = simpledialog.askstring('Edit parameter', self.fields_view.item(ident, 'text'),
                                       initialvalue=raw, parent=self.root)
        if value is not None and value != raw:
            text = self.project.files[path]
            new = text[:node.start_mark.index] + value + text[node.end_mark.index:]
            self.modify(self.project.update, path, new, scalar_edit=True)

    def modify(self, callback, *args, scalar_edit=False):
        before = self.project.files.copy()
        key = next(iter(self.tree.selection()), None)
        try:
            callback(*args)
        except ERRORS as error:
            self.error(error)
            return False
        if before != self.project.files:
            if self.player:
                self.track_edits &= scalar_edit and len(self.rows) == len(self.project.rows)
                self.clear_mark()
            self.history = self.history[-49:] + [before]
            self.future.clear()
            self.refresh(key)
        return True

    def restore(self, stack, other):
        if stack and not self.pending():
            if self.player:
                self.track_edits = False
                self.clear_mark()
            other.append(self.project.files)
            self.project.files = stack.pop()
            self.project.rebuild()
            self.refresh()

    def undo(self):
        if self.pending():
            try:
                self.source.edit_undo()
            except tk.TclError:
                pass
        else:
            self.restore(self.history, self.future)

    def redo(self):
        if self.root.focus_get() == self.source:
            try:
                self.source.edit_redo()
                return
            except tk.TclError:
                pass
        self.restore(self.future, self.history)

    def apply(self):
        return not self.pending() or self.modify(self.project.update, self.path, self.source.get('1.0', 'end-1c'))

    def change(self, command, argument=None):
        if self.pending():
            self.status.set('Apply YAML first  ·  Ctrl+Enter')
            return False
        keys = list(self.tree.selection())
        if not keys:
            return False
        keys.sort(key=int)
        return self.modify(self.project.edit, keys, command, argument)

    def wrap(self):
        count = simpledialog.askinteger('Loop', 'Repetitions', minvalue=1, maxvalue=1000, initialvalue=2)
        if count:
            self.change('loop', count)

    def snippets(self):
        self.menu.tk_popup(self.root.winfo_pointerx(), self.root.winfo_pointery())

    def extract(self):
        if self.project.saved[self.project.path] is None and not self.save():
            return
        folder = self.project.path.parent / 'snippets'
        path = filedialog.asksaveasfilename(initialdir=folder if folder.is_dir() else folder.parent,
                                            defaultextension='.yaml', title='New snippet in a subdirectory')
        if path:
            self.change('extract', path)

    def include(self):
        if self.project.saved[self.project.path] is None and not self.save():
            return
        if not self.tree.selection():
            return
        parent = self.project.rows[self.tree.selection()[0]].path.parent
        name = filedialog.askopenfilename(initialdir=parent, filetypes=[('YAML', '*.yaml *.yml')])
        if name:
            self.change('insert', {'include': os.path.relpath(name, parent)})

    def compose(self):
        self.popup = tk.Toplevel(self.root)
        self.popup.title('Insert block  ·  Sequence presets')
        self.popup.geometry('440x680')
        self._composer(self.popup)
        self.popup.grab_set()

    def add_block(self):
        try:
            if self.change('insert', self.make_block()):
                self.popup.destroy()
        except ERRORS as error:
            self.error(error)

    def load_preset(self):
        try:
            args = {k: float(v.get()) for k, v in self.recipe_fields.items() if k != 'gait'}
            sequence = preset(self.recipe.get(), gait=self.recipe_fields['gait'].get(),
                              clockwise=self.clockwise.get(), **args)
            if self.may_replace():
                self.replace(Project(sequence.name + '.yaml', sequence.to_yaml(recipe=False)))
                self.popup.destroy()
        except ERRORS as error:
            self.error(error)

    def new(self):
        if self.may_replace():
            self.replace(Project('new.yaml', 'name: new\nactions:\n  - hold_pose_s: 1.0\n'))

    def may_replace(self):
        return not (self.pending() or self.project.dirty()) or messagebox.askyesno(
            'Unsaved changes', 'Discard all unsaved edits, including snippet edits?')

    def open_file(self):
        path = filedialog.askopenfilename(initialdir=CATALOG, filetypes=[('YAML', '*.yaml *.yml')])
        if path and self.may_replace():
            try:
                self.replace(Project(path))
            except ERRORS as error:
                self.error(error)

    def save(self):
        if not self.apply():
            return False
        p = self.project
        try:
            if p.saved[p.path] is None:
                name = filedialog.asksaveasfilename(initialdir=CATALOG, initialfile=p.path.name,
                                                    defaultextension='.yaml')
                if not name:
                    return False
                target = Path(name).resolve()
                new = Project(target, p.files[p.path])
                if target.exists():
                    new.saved[target] = target.read_text(encoding='utf-8')
                new.save()
                self.replace(new)
            else:
                p.save()
            self.status.set(f'Saved  ·  {self.project.path}')
            self.root.title('Nira  ·  ' + self.project.path.name)
            return True
        except ERRORS as error:
            self.error(error)
            return False

    def open_rviz(self):
        if self.rviz and self.rviz.poll() is None:
            return
        try:
            self.rviz = subprocess.Popen(['ros2', 'launch', 'nira_gazebo', 'visualization_rviz.launch.py',
                                          'sequence_studio:=true'], start_new_session=True)
            self.status.set('Starting RViz  ·  Offline movement')
        except OSError as error:
            self.error(error)

    def play(self):
        if self.player or not self.save():
            return
        try:
            self.player = subprocess.Popen(preview_command(self.project), stdout=subprocess.PIPE)
        except ERRORS as error:
            self.error(error)
            return
        os.set_blocking(self.player.stdout.fileno(), False)
        self.track_edits = True
        self.steps = self.project.steps
        self.rows = self.project.rows
        self.follow.set(True)
        self.progress.set('Waiting for offline movement  ·  Start RViz')
        self.poll_player()

    def poll_player(self):
        proc = self.player
        code = proc.poll()
        for line in iter(proc.stdout.readline, b''):
            if line.startswith(b'STEP '):
                self.mark(int(line.split()[1]))
        if code is None:
            self.timer = self.root.after(25, self.poll_player)
        else:
            proc.stdout.close()
            self.player = None
            self.clear_mark()
            self.progress.set({0: 'Finished', 2: 'Brain rejected YAML  ·  See terminal',
                               3: 'Playback group count mismatch', 4: 'Movement aborted',
                               5: 'Offline movement unavailable  ·  Start Studio RViz'}.get(
                                   code, f'Player exited ({code})'))

    def clear_mark(self):
        if self.active in self.project.rows and self.tree.exists(self.active):
            self.tree.item(self.active, tags=(), text=self.project.rows[self.active].label)
        self.active = None
        self.source.tag_remove('running', '1.0', 'end')

    def mark(self, index):
        self.clear_mark()
        key, turns = self.steps[index]
        row = self.rows[key]
        self.progress.set('   ·   '.join([f'▶  {index+1}/{len(self.steps)}', *turns,
                                         row.label, f'{row.path.name} : {row.line}']))
        if self.project.rows is not self.rows:
            # Scalar edits keep the same outline. Never highlight an unrelated
            # block after inserting or moving actions during a take.
            if not self.track_edits or key not in self.project.rows:
                return
            row = self.project.rows[key]
        self.active = key
        self.tree.item(key, tags=('running',), text='▶  ' + row.label)
        if self.follow.get() and not self.pending():
            self.tree.see(key)
            self.tree.selection_set(key)
            self.highlight(row, 'running')

    def stop(self):
        if self.player:
            self.root.after_cancel(self.timer)
            self.player.terminate()
            try:
                self.player.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.player.kill()
                self.player.wait()
            self.player.stdout.close()
            self.player = None
            self.clear_mark()
            self.progress.set('Stopped')

    def close(self):
        if self.may_replace():
            self.stop()
            if self.rviz and self.rviz.poll() is None:
                self.rviz.send_signal(signal.SIGINT)
            self.root.destroy()

    def error(self, error):
        messagebox.showerror('Sequence Studio', str(error), parent=self.root)


def launch(path, text=None, name=None):
    project = Project(path or 'sequence.yaml', text)
    if name:
        import json
        node = project.documents[project.path][0]['name']
        source = project.files[project.path]
        project.update(project.path, source[:node.start_mark.index] + json.dumps(name) + source[node.end_mark.index:])
    root = tk.Tk()
    Studio(root, project)
    root.mainloop()
