"""Source-preserving editing and playback locations for a Nira YAML project."""
from dataclasses import dataclass
from pathlib import Path
import os
import re
import textwrap

import yaml

from sequence_generator import write_yaml


class SourceLoader(yaml.BaseLoader):
    """Keep scalar spelling, alias use sites and the last token before trailing comments."""

    def get_event(self):
        event = super().get_event()
        if event and event.start_mark.index != event.end_mark.index:
            self.last_token = event.end_mark
        return event

    def compose_node(self, parent, index):
        event = self.peek_event()
        node = super().compose_node(parent, index)
        if isinstance(event, yaml.AliasEvent):
            node = yaml.ScalarNode('alias', event.anchor, event.start_mark, event.end_mark)
        node.last = self.last_token
        if event.anchor and not isinstance(event, yaml.AliasEvent):
            self.definitions[event.anchor] = node
        return node


def mapping(node):
    if not isinstance(node, yaml.MappingNode):
        raise ValueError('Expected YAML mapping')
    result = {}
    for key, value in node.value:
        if not isinstance(key, yaml.ScalarNode) or key.value in result:
            raise ValueError(f'Invalid or duplicate key on line {key.start_mark.line + 1}')
        result[key.value] = value
    return result


@dataclass
class Row:
    parent: str
    path: Path
    node: yaml.Node
    label: str
    action: bool = False

    @property
    def line(self):
        return self.node.start_mark.line + 1

    @property
    def last(self):
        return self.node.last.line + int(bool(self.node.last.column))

    def bounds(self, text):
        start = self.node.start_mark.index - self.node.start_mark.column
        end = text.find('\n', self.node.last.index - int(not self.node.last.column))
        return start, len(text) if end < 0 else end + 1


class Project:
    def __init__(self, path, text=None):
        self.path = Path(path).resolve()
        self.files = {}
        self.saved = {}
        if text is not None:
            self.files[self.path] = text
            self.saved[self.path] = None
        self.rebuild()

    def rebuild(self):
        self.rows = {}
        self.steps = []
        self.documents = {}
        self._file(self.path, '', (), 0)
        if not self.steps:
            raise ValueError('Empty sequence')

    def _read(self, path):
        if path not in self.documents:
            if path not in self.files and path in self.saved and self.saved[path] is not None:
                self.files[path] = self.saved[path]
            if path not in self.files:
                self.saved[path] = self.files[path] = path.read_text(encoding='utf-8')
            loader = SourceLoader(self.files[path])
            loader.definitions = {}
            try:
                doc = mapping(loader.get_single_node())
                self.documents[path] = doc, loader.definitions
            finally:
                loader.dispose()
        return self.documents[path]

    def _row(self, parent, path, node, label, action=False):
        key = str(len(self.rows))
        self.rows[key] = Row(parent, path, node, label, action)
        return key

    def _file(self, path, parent, stack, depth):
        if path in stack or len(stack) >= 64:
            raise ValueError(f'Circular or excessive include: {path}')
        doc, anchors = self._read(path)
        allowed = {'actions', 'variables', 'imports'}
        if not parent:
            allowed.update(('name', 'trigger'))
        if set(doc) - allowed:
            raise ValueError(f'Unexpected keys in {path.name}: {set(doc) - allowed}')
        if not parent and 'name' not in doc:
            raise ValueError('Open the named sequence that includes this snippet')
        scope = {}
        imports = doc.get('imports')
        if imports:
            if not isinstance(imports, yaml.SequenceNode):
                raise ValueError('Expected imports list')
            for item in imports.value:
                source = (path.parent / scalar(item)).resolve()
                imported, aliases = self._read(source)
                if set(imported) != {'variables'}:
                    raise ValueError(f'Expected variables in {source}')
                self._row(parent, source, imported['variables'], '↗  ' + source.name)
                for name, value in mapping(imported['variables']).items():
                    if name in scope:
                        raise ValueError('Duplicate import: ' + name)
                    scope[name] = (value, aliases)
        if 'variables' in doc:
            self._row(parent, path, doc['variables'], 'Variables')
            for name, value in mapping(doc['variables']).items():
                scope[name] = (value, anchors)

        def resolve(node, aliases=anchors, level=0):
            if level >= 64:
                raise ValueError('Circular or excessive YAML reference')
            if node.tag == 'alias':
                return resolve(aliases[node.value], aliases, level + 1)
            if isinstance(node, yaml.ScalarNode):
                ref = re.fullmatch(r'\$\{([^}]+)\}', node.value)
                if ref:
                    name = ref[1]
                    if name not in scope:
                        raise ValueError('Unknown variable: ' + name)
                    target, context = scope[name]
                    return resolve(target, context, level + 1)
            return node

        def validate(node, aliases, level=0):
            if level >= 64:
                raise ValueError('Circular or excessive YAML nesting')
            node = resolve(node, aliases)
            if id(node) in checked:
                return
            if isinstance(node, yaml.MappingNode):
                for child in mapping(node).values():
                    validate(child, aliases, level + 1)
            elif isinstance(node, yaml.SequenceNode):
                for child in node.value:
                    validate(child, aliases, level + 1)
            checked.add(id(node))

        checked = set()
        for value, aliases in scope.values():
            validate(value, aliases)
        if 'actions' not in doc:
            raise ValueError(f'Missing actions in {path.name}')
        validate(doc['actions'], anchors)

        def actions(items, parent, depth):
            if not isinstance(items, yaml.SequenceNode) or not items.value:
                raise ValueError('Expected non-empty actions list')
            for node in items.value:
                action = mapping(resolve(node))
                if not action or (len(action) > 1 and {'loop', 'include'} & action.keys()):
                    raise ValueError('Loop and include must be single entries')
                if 'include' in action:
                    source = (path.parent / scalar(resolve(action['include']))).resolve()
                    key = self._row(parent, path, node, '↳  ' + source.name, True)
                    self._file(source, key, stack + (path,), depth)
                elif 'loop' in action:
                    loop = mapping(resolve(action['loop']))
                    if set(loop) != {'times', 'actions'}:
                        raise ValueError('Loop needs times and actions')
                    count = int(scalar(resolve(loop['times'])))
                    if not 1 <= count <= 1000 or depth >= 16:
                        raise ValueError('Loop limit: 1–1000 repeats, 16 levels')
                    key = self._row(parent, path, node, f'↻  Repeat × {count}', True)
                    start = len(self.steps)
                    actions(loop['actions'], key, depth + 1)
                    body = self.steps[start:]
                    if start + count * len(body) > 10000:
                        raise ValueError('More than 10000 groups')
                    self.steps[start:] = [(row, (f'{i + 1}/{count}',) + turns)
                                          for i in range(count) for row, turns in body]
                else:
                    valid = {'hold_pose_s', 'body_pose', 'movement', 'velocity', 'system',
                             'music', 'say', 'chat', 'listening', 'observe', 'RequestMovementType',
                             'RequestVelocity', 'RequestSystem', 'RequestMusic', 'RequestTalking',
                             'RequestChat', 'RequestListening'}
                    if set(action) - valid:
                        raise ValueError(f'Unknown action: {set(action) - valid}')
                    if len(self.steps) >= 10000:
                        raise ValueError('More than 10000 groups')
                    label = ' + '.join(action)
                    for kind in ('movement', 'body_pose'):
                        if kind in action:
                            fields = mapping(resolve(action[kind]))
                            if 'name' in fields:
                                label = scalar(resolve(fields['name']))
                            if 'duration_s' in fields:
                                label += '   ·   ' + scalar(resolve(fields['duration_s'])) + ' s'
                    if 'hold_pose_s' in action:
                        label = 'Hold   ·   ' + scalar(resolve(action['hold_pose_s'])) + ' s'
                    key = self._row(parent, path, node, label, True)
                    self.steps.append((key, ()))

        actions(doc['actions'], parent, depth)

    def update(self, path, text):
        before = self.files.copy()
        old = self.rows, self.steps, self.documents
        self.files[path] = text
        try:
            self.rebuild()
        except Exception:
            self.files = before
            self.rows, self.steps, self.documents = old
            raise

    def edit(self, keys, command, argument=None):
        rows = [self.rows[key] for key in keys]
        row = rows[0]
        text = self.files[row.path]
        siblings = [key for key, item in self.rows.items()
                    if item.action and item.parent == row.parent and item.path == row.path]
        if not row.action or siblings[siblings.index(keys[0]):][:len(keys)] != keys:
            raise ValueError('Select consecutive actions in one list')
        start, end = row.bounds(text)[0], rows[-1].bounds(text)[1]
        chunk = text[start:end]
        indent = re.match(r' *', chunk)[0]
        if any(not text[item.bounds(text)[0]:].startswith(indent + '- ') for item in rows):
            raise ValueError('Edit inline lists in the YAML pane')
        if command == 'loop':
            replacement = (indent + '- loop:\n' + indent + '    times: ' + str(argument) +
                           '\n' + indent + '    actions:\n' + textwrap.indent(chunk, '      '))
        elif command == 'insert':
            replacement = chunk.rstrip('\n') + '\n' + textwrap.indent(
                yaml.safe_dump([argument], sort_keys=False, allow_unicode=True), indent)
        elif command == 'extract':
            target = Path(argument).resolve()
            if target.exists() or target in self.files:
                raise ValueError('Choose a new snippet filename')
            reference = os.path.relpath(target, row.path.parent)
            replacement = textwrap.indent(yaml.safe_dump([{'include': reference}]), indent)
            self.files[target] = 'actions:\n' + textwrap.dedent(chunk)
            self.saved[target] = None
            try:
                self.update(row.path, text[:start] + replacement + text[end:])
            except Exception:
                del self.files[target]
                del self.saved[target]
                raise
            return
        elif command == 'duplicate':
            replacement = chunk.rstrip('\n') + '\n' + chunk
        elif command == 'delete':
            replacement = ''
        elif command in ('up', 'down'):
            if command == 'up':
                index = siblings.index(keys[0]) - 1
                if index < 0:
                    return
                left = self.rows[siblings[index]].bounds(text)[0]
                replacement = chunk.rstrip('\n') + '\n' + text[left:start]
                start = left
            else:
                index = siblings.index(keys[-1]) + 1
                if index == len(siblings):
                    return
                right = self.rows[siblings[index]].bounds(text)[1]
                replacement = text[end:right].rstrip('\n') + '\n' + chunk
                end = right
        else:
            raise ValueError(command)
        self.update(row.path, text[:start] + replacement + text[end:])

    def dirty(self):
        return [path for path, text in self.files.items() if self.saved[path] != text]

    def save(self):
        for path in self.dirty():
            if path not in self.documents:
                raise ValueError(f'Unsaved detached file: {path}. Restore its reference or undo its edits.')
        for path, original in self.saved.items():
            if path in self.documents and original is not None and path.read_text(encoding='utf-8') != original:
                raise ValueError(f'File changed on disk. Reopen before saving: {path}')
        for path in reversed(self.dirty()):
            write_yaml(path, self.files[path], force=self.saved[path] is not None)
            self.saved[path] = self.files[path]


def scalar(node):
    if not isinstance(node, yaml.ScalarNode):
        raise ValueError(f'Expected scalar on line {node.start_mark.line + 1}')
    return node.value
