"""The Task Composer graph of one planning run, from the DOT text the server returns.

``PlanningResponse.dotgraph`` holds every node of the pipeline with its status, time and message,
and the edges between them. A sub-pipeline is a node in its parent and a ``cluster`` of its own.
This reads that structure and redraws it with short labels (the original ones hold UUIDs and
data keys), keeping Tesseract's shapes, colours and edges. Best effort: unreadable text gives an
empty graph. No ROS, no UI.
"""

import heapq
import re
import subprocess
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

_QUOTED = r'"((?:[^"\\]|\\.)*)"'
_CLUSTER = re.compile(r'subgraph cluster_(\w+) \{.*?label\s*=\s*' + _QUOTED, re.DOTALL)
_NODE = re.compile(r'^node_(\w+) \[([^\n"]*?)label\s*=\s*' + _QUOTED + r'([^\n]*?)\];', re.MULTILINE)
_EDGE = re.compile(r'^node_(\w+) -> node_(\w+)(?: \[([^\]\n]*(?:"[^"]*"[^\]\n]*)*)\])?;', re.MULTILINE)
_TIME = re.compile(r'\\lTime: ([0-9.]+)s')
_CODE = re.compile(r'Status Code: (-?\d+)')
_MESSAGE = re.compile(r'Status Msg: (.*?)(?:\\l|$)', re.DOTALL)
_FILL = re.compile(r'\bfillcolor=(\w+)')
_COLOR = re.compile(r'(?<!fill)\bcolor=(\w+)')

NOT_RUN = 'white'
SUBGRAPH_PREFIX = 'Subgraph: '
LABEL_LIMIT = 70  # characters of a message in the drawing
SHADES = {'green': '"#a6e3a1"', 'red': '"#f5a3a3"'}  # lighter fills: black text stays readable


@dataclass(frozen=True)
class Node:
    node_id: str
    name: str
    color: str                      # Tesseract's: green, red, white (did not run) ...
    status_code: Optional[int]
    seconds: Optional[float]
    message: str
    is_subgraph: bool
    attributes: str                 # shape, colours and style, as in the original

    @property
    def ran(self) -> bool:
        return self.status_code is not None


@dataclass
class Cluster:
    cluster_id: str
    name: str
    seconds: Optional[float]
    node_ids: List[str] = field(default_factory=list)
    edges: List[Tuple[str, str, str]] = field(default_factory=list)  # source, target, attributes


@dataclass(frozen=True)
class Step:
    """A node that ran, in running order."""

    node: Node
    depth: int          # 0: in the requested pipeline


@dataclass
class TaskGraph:
    nodes: Dict[str, Node] = field(default_factory=dict)
    clusters: List[Cluster] = field(default_factory=list)  # the requested pipeline first

    def __bool__(self) -> bool:
        return bool(self.nodes)

    def steps(self) -> List[Step]:
        """The nodes that ran, in the order the edges allow, sub-pipelines in place."""
        if not self.clusters:
            return []
        by_id = {cluster.cluster_id: cluster for cluster in self.clusters}
        out: List[Step] = []

        def walk(cluster: Cluster, depth: int) -> None:
            for node_id in _ordered(cluster):
                node = self.nodes[node_id]
                if not node.ran:
                    continue
                out.append(Step(node, depth))
                if node.is_subgraph and node_id in by_id:
                    walk(by_id[node_id], depth + 1)

        walk(self.clusters[0], 0)
        return out

    def compact_dot(self) -> str:
        lines = ['digraph TaskComposer {',
                 'rankdir=TB; nodesep=0.3; ranksep=0.35;',
                 'node [fontname="Helvetica", fontsize=11]; edge [fontname="Helvetica", fontsize=9];']
        for cluster in self.clusters:
            title = cluster.name + (f'  {cluster.seconds:.3f} s' if cluster.seconds is not None else '')
            lines.append(f'subgraph cluster_{cluster.cluster_id} {{')
            lines.append(f'color=black; fontname="Helvetica"; fontsize=12; label="{_escape(title)}";')
            for node_id in cluster.node_ids:
                node = self.nodes[node_id]
                label = [_escape(node.name)]
                if node.seconds is not None:
                    label.append(f'{node.seconds:.3f} s')
                if node.color == 'red' and node.message and not node.is_subgraph:
                    label.append(_escape(_shorten(node.message)))
                attributes = node.attributes.strip().strip(',').strip()
                attributes = _FILL.sub(lambda m: f'fillcolor={SHADES.get(m.group(1), m.group(1))}', attributes)
                lines.append(f'node_{node_id} [{attributes}, label="' + '\\n'.join(label) + '"];')
            for source, target, attributes in cluster.edges:
                lines.append(f'node_{source} -> node_{target}' + (f' [{attributes}]' if attributes else '') + ';')
            lines.append('}')
        lines.append('}')
        return '\n'.join(lines)


def _ordered(cluster: Cluster) -> List[str]:
    """Topological order of a cluster's nodes; ties (and cycles) in file order."""
    index = {node_id: i for i, node_id in enumerate(cluster.node_ids)}
    waiting = {node_id: 0 for node_id in cluster.node_ids}
    after: Dict[str, List[str]] = {node_id: [] for node_id in cluster.node_ids}
    for source, target, _ in cluster.edges:
        if source in index and target in index:
            after[source].append(target)
            waiting[target] += 1
    ready = [index[n] for n, count in waiting.items() if count == 0]
    heapq.heapify(ready)
    out = []
    while ready:
        node_id = cluster.node_ids[heapq.heappop(ready)]
        out.append(node_id)
        for target in after[node_id]:
            waiting[target] -= 1
            if waiting[target] == 0:
                heapq.heappush(ready, index[target])
    return out + [n for n in cluster.node_ids if n not in out]


def parse(dotgraph: str) -> TaskGraph:
    graph = TaskGraph()
    text = dotgraph or ''
    starts = [match.start() for match in re.finditer(r'^subgraph cluster_', text, re.MULTILINE)]
    for number, start in enumerate(starts):
        block = text[start:starts[number + 1] if number + 1 < len(starts) else len(text)]
        header = _CLUSTER.match(block)
        if header is None:
            continue
        label = header.group(2)
        cluster = Cluster(header.group(1), label.split('\\n', 1)[0], _seconds(label))
        for match in _NODE.finditer(block):
            node_id, label = match.group(1), match.group(3)
            attributes = f'{match.group(2)}{match.group(4)}'.replace('nojustify=true', '')
            attributes = ', '.join(a.strip() for a in attributes.split(',') if a.strip())
            graph.nodes[node_id] = _node(node_id, label, attributes)
            cluster.node_ids.append(node_id)
        cluster.edges = [(m.group(1), m.group(2), (m.group(3) or '').strip()) for m in _EDGE.finditer(block)]
        graph.clusters.append(cluster)
    return graph


def _node(node_id: str, label: str, attributes: str) -> Node:
    name = label.split('\\n', 1)[0]
    subgraph = name.startswith(SUBGRAPH_PREFIX)
    if subgraph:
        name = name[len(SUBGRAPH_PREFIX):]
    fill = _FILL.search(attributes) or _COLOR.search(attributes)
    code, message = _CODE.search(label), _MESSAGE.search(label)
    return Node(node_id, name, fill.group(1) if fill else NOT_RUN,
                int(code.group(1)) if code else None, _seconds(label),
                _clean(message.group(1)) if message else '', subgraph, attributes)


def _seconds(label: str) -> Optional[float]:
    match = _TIME.search(label)
    return float(match.group(1)) if match else None


def _clean(message: str) -> str:
    """One line, without the legend line some tasks put in front of the data."""
    lines = [line for line in message.replace('\\n', '\n').splitlines() if not line.startswith('Format:')]
    return ' '.join(' '.join(lines).split())


def _shorten(text: str) -> str:
    return text if len(text) <= LABEL_LIMIT else text[:LABEL_LIMIT - 1] + '…'


def _escape(text: str) -> str:
    return text.replace('\\', '\\\\').replace('"', '\\"')


def render_svg(dot_text: str, timeout: float = 15.0) -> str:
    """SVG of a DOT text by Graphviz ``dot``; raises RuntimeError with the reason."""
    try:
        run = subprocess.run(['dot', '-Tsvg'], input=dot_text.encode(), capture_output=True, timeout=timeout,
                             check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise RuntimeError(f'Graphviz "dot" did not run: {error}') from error
    if run.returncode != 0:
        raise RuntimeError(run.stderr.decode(errors='replace').strip() or 'Graphviz "dot" failed')
    svg = run.stdout.decode(errors='replace')
    return svg[svg.find('<svg'):]
