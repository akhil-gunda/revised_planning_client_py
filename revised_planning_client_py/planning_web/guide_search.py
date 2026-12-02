"""Search the text of the guide: its pages cut into passages, and the passages that match what was
typed, with the words highlighted. No widgets."""

import math
import re
from typing import List, NamedTuple, Sequence, Tuple

from revised_planning_client_py.planning_web import help_text, pipeline_guide

HEADING = '##### '  # a heading inside a page: each starts a passage of its own
MIN_LENGTH = 2      # shorter words are not searched
LIMIT = 15          # passages shown
MARK = '<mark>{}</mark>'
# Not marked beside other words: they would light up all over, also inside longer words.
COMMON = frozenset('a an and are as at be by for from in is it no not of on or the to with'.split())


class Passage(NamedTuple):
    where: str  # the folders it is in: 'When planning fails › OMPL'
    text: str   # markdown


class Found(NamedTuple):
    passages: Tuple[Passage, ...]  # the best first, at most LIMIT
    total: int                     # how many matched
    every_word: bool               # False: some of these do not have every word
    explained: int = 0             # how many of the first explain a message typed in full


def _split(text: str) -> List[str]:
    """A page with headings: its introduction and one part per heading. Another page: its blocks
    between empty lines. A line in bold on its own stays with what follows it."""
    if any(line.startswith(HEADING) for line in text.splitlines()):
        parts = re.split(rf'\n(?={HEADING})', '\n' + text)
        return [part.strip() for part in parts if part.strip()]
    out: List[str] = []
    title = ''
    for block in re.split(r'\n\s*\n', text.strip()):
        if re.fullmatch(r'\*\*[^\n]+\*\*[^\n.]*', block):
            title += block + '\n\n'
            continue
        out.append(title + block)
        title = ''
    return out + ([title.strip()] if title else [])


def _pages() -> List[Tuple[str, str]]:
    """(where, text) of every page, in the order of the guide."""
    pages: List[Tuple[str, str]] = []

    def add(where: str, content) -> None:
        if isinstance(content, str):
            pages.append((where, content))
            return
        for title, sub in content:
            add(f'{where} › {title}', sub)

    for number, (title, content) in enumerate(help_text.SECTIONS):
        if number == help_text.BEFORE_PIPELINES:
            which = 'Which pipeline?'
            add(which, pipeline_guide.CHOOSE)
            for name in pipeline_guide.CARDS:
                add(f'{which} › {name}', pipeline_guide.card(name))
            add(f'{which} › The steps', pipeline_guide.STEPS)
            add(f'{which} › Variants', pipeline_guide.VARIANTS)
        add(title, content)
    return pages


PASSAGES = tuple(Passage(where, part) for where, text in _pages() for part in _split(text))


def _plain(text: str) -> str:
    """As it is read: without the markup, on one line, in lower case."""
    text = re.sub(r'<[^<>]*>|[*`#|]', ' ', text)
    return ' '.join(text.split()).casefold()


def _messages(passage: Passage) -> List[str]:
    """The messages the heading of a passage names, as far as they are always written the same."""
    if not passage.text.startswith(HEADING):
        return []
    heading = passage.text.splitlines()[0][len(HEADING):]
    heading = re.sub(r'\s*\*\(?[^*]*\)?\*$', '', heading)  # a note in italics behind it
    heading = heading.split(' Step ')[0]                    # a contact's numbers and links follow
    parts = (_plain(part.split('…')[0]).strip(" :'!.") for part in heading.split(' · '))
    return [part for part in parts if len(part) >= 10]


def _explaining(query: str, passages: Sequence[Passage]) -> List[int]:
    """The passages whose message is in ``query``: those with a status code first, then the longer
    messages."""
    typed = _plain(query)
    found = []
    for number, passage in enumerate(passages):
        inside = [message for message in _messages(passage) if message in typed]
        if inside:
            found.append((max(('_' in message, len(message)) for message in inside), number))
    return [number for _, number in sorted(found, key=lambda item: item[0], reverse=True)]


def words_of(query: str) -> List[str]:
    """The words to search for. Punctuation around them is dropped, so that a pasted message
    works."""
    words = (word.strip('.,:;!?\'"()[]{}<>*`#|…·-–—') for word in query.casefold().split())
    return list(dict.fromkeys(word for word in words if len(word) >= MIN_LENGTH))


def search(query: str, passages: Sequence[Passage] = PASSAGES) -> Found:
    """First the passages that explain a message that ``query`` holds, as when it was pasted. Then
    the passages with every word (also in the names of their folders): those with the words in a
    heading first, else in the order of the guide. If none has every word, those with the rarest
    of the words."""
    words = words_of(query)
    if not words:
        return Found((), 0, True)
    texts = [_plain(f'{p.where} {p.text}') for p in passages]
    heads = [_plain(f'{p.where} ' + (p.text.splitlines()[0] if p.text.startswith(HEADING) else ''))
             for p in passages]
    having = {word: [word in text for text in texts] for word in words}
    first = _explaining(query, passages)

    def found(others: List[int], every_word: bool) -> Found:
        numbers = first + [i for i in others if i not in first]
        every_word = every_word and all(all(having[word][i] for word in words) for i in first)
        return Found(tuple(passages[i] for i in numbers[:LIMIT]), len(numbers), every_word, len(first))

    full = [i for i in range(len(passages)) if all(having[word][i] for word in words)]
    if full:
        full.sort(key=lambda i: -sum(word in heads[i] for word in words))
        return found(full, True)
    # A rare word says more than a common one.
    worth = {word: math.log(len(passages) / sum(having[word])) for word in words if any(having[word])}
    scores = [sum(value * (having[word][i] + (word in heads[i])) for word, value in worth.items())
              for i in range(len(passages))]
    best = max(scores, default=0.0)
    close = sorted((i for i, score in enumerate(scores) if score > best / 2), key=lambda i: -scores[i])
    return found(close, False)


def _matching_rows(text: str, words: Sequence[str]) -> str:
    """A passage that is a table: its head and the rows with every word, if any has them."""
    lines = text.splitlines()
    if len(lines) < 3 or not all(line.startswith('|') for line in lines):
        return text
    rows = [line for line in lines[2:] if all(word in _plain(line) for word in words)]
    return '\n'.join(lines[:2] + rows) if rows else text


def highlight(text: str, words: Sequence[str]) -> str:
    """Marks the words in markdown. Code and HTML tags stay as they are: a mark in them would be
    shown as text, or break them."""
    if not words:
        return text
    found = re.compile('|'.join(re.escape(word) for word in sorted(words, key=len, reverse=True)),
                       re.IGNORECASE)
    parts = re.split(r'(`[^`]*`|<[^<>]*>)', text)  # the odd ones stay
    parts[::2] = [found.sub(lambda match: MARK.format(match.group(0)), part) for part in parts[::2]]
    return ''.join(parts)


def results_markdown(query: str) -> str:
    """What the guide shows for ``query``; '' when there is nothing to search for."""
    words = words_of(query)
    if not words:
        return ''
    result = search(query)
    if not result.passages:
        return '**Nothing found.** Try fewer or shorter words, or a part of the error message.'
    if result.every_word:
        head = f'**{result.total} match{"es" if result.total != 1 else ""}**'
    elif result.explained:
        head = '**Your message is explained first,** then related passages.'
    else:
        head = '**No passage has every word.** The closest ones:'
    if result.total > len(result.passages):
        head += f' The first {len(result.passages)} are shown: add a word to narrow it down.'
    marked = [word for word in words if word not in COMMON] or words
    blocks = [f'<small>**{passage.where}**</small>\n\n'
              + highlight(_matching_rows(passage.text, words) if result.every_word else passage.text, marked)
              for passage in result.passages]
    return '\n\n---\n\n'.join([head] + blocks)
