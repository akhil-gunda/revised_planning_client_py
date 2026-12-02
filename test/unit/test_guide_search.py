"""The search of the web UI's guide: what is found, and that highlighting keeps the markup."""

import re

import pytest

from revised_planning_client_py.planning_ui import planner_help
from revised_planning_client_py.planning_web import guide_search as search
from revised_planning_client_py.planning_web import help_text


def where(query):
    return [passage.where for passage in search.search(query).passages]


def test_every_page_can_be_found():
    places = {passage.where for passage in search.PASSAGES}
    for title, content in help_text.SECTIONS:
        if isinstance(content, str):
            assert title in places
        else:
            assert {f'{title} › {sub}' for sub, _ in content} <= places
    assert 'Which pipeline? › FreespacePipeline' in places


def test_every_pipeline_without_a_contact_check_is_found_by_name():
    for name in planner_help.PIPELINE_NAMES:
        if not planner_help.pipeline(name).contact_check:
            assert 'Which pipeline? › Variants' in where(name), name


def test_an_error_code_shows_its_own_passage():
    found = search.search('opt_time_limit')
    assert found.every_word
    first = found.passages[0]
    assert first.where == 'When planning fails › TrajOpt (OPT_ codes)'
    assert first.text.startswith('##### OPT_TIME_LIMIT')
    assert 'OPT_FAILED' not in first.text


def test_every_word_must_be_there():
    found = search.search('contact margin')
    assert found.every_word and found.passages
    for passage in found.passages:
        text = f'{passage.where} {passage.text}'.casefold()
        assert 'contact' in text and 'margin' in text


def test_a_pasted_message_finds_its_page():
    message = ("TrajOptMotionPlannerTask: Failed to find valid solution: OPT_PENALTY_ITERATION_LIMIT; "
               "Task Composer task 'TrajOptPipeline' failed in node 'ErrorTask' (namespace 'ErrorTask'): "
               'Error (Abort Triggered) [status_code=0, return_value=0] zzz_not_in_the_guide')
    found = search.search(message)
    assert not found.every_word
    assert any('OPT_PENALTY_ITERATION_LIMIT' in passage.text for passage in found.passages[:3])


@pytest.mark.parametrize('message, heading', [
    # The guide quotes this one as an example: the quote has every word, and explains nothing.
    ("TrajOptMotionPlannerTask: Failed to find valid solution: OPT_PENALTY_ITERATION_LIMIT; Task Composer "
     "task 'TrajOptPipeline' failed in node 'ErrorTask'", 'OPT_PENALTY_ITERATION_LIMIT'),
    ('DiscreteContactCheckTask: Contact(s) found: Step 7.2: [wrist_3_link, table] @ -0.0042', 'Contact(s) found'),
    ('OMPLMotionPlannerTask: Exception thrown: In OMPLRealVectorMoveProfile: All goal states are either in '
     'collision or outside limits', 'All goal states'),
    ('MinLengthTask: MinLengthTask, failed to subdivid!', 'MinLengthTask, failed to subdivid!'),
    ('DescartesMotionPlannerTask: Failed to build graph', 'Failed to build graph'),
    ('Failed to apply request-specific profile overrides: pair margin override type is NONE', 'Failed to apply'),
])
def test_a_pasted_message_shows_its_explanation_first(message, heading):
    first = search.search(message).passages[0]
    assert first.text.startswith(f'##### {heading}'), first


def test_nothing_to_search_for_and_nothing_found():
    assert search.results_markdown('') == ''
    assert search.results_markdown('  a  : ') == ''
    assert search.results_markdown('qqqqzz').startswith('**Nothing found.**')


def test_only_the_first_matches_are_shown():
    found = search.search('the')
    assert len(found.passages) == search.LIMIT < found.total
    assert 'add a word' in search.results_markdown('the')


def test_a_table_shows_its_matching_rows():
    text = search.results_markdown('Red ghost collides').replace('<mark>', '').replace('</mark>', '')
    assert '| Red ghost |' in text and '| Blue ghost |' not in text
    assert '| In the 3D view | Meaning |' in text


def test_highlighting_leaves_code_and_tags_alone():
    marked = search.highlight('Set `default_margin` to a <small>small margin</small>.', ['margin', 'small', 'mark'])
    assert marked == ('Set `default_margin` to a <small><mark>small</mark> <mark>margin</mark></small>.')


def test_common_words_are_marked_only_on_their_own():
    assert '<mark>in</mark>' not in search.results_markdown('contact in the margin').casefold()
    assert '<mark>the</mark>' in search.results_markdown('the').casefold()


def test_highlighting_does_not_change_the_text():
    for query in ('margin', 'mark small', '(', 'plan failed'):
        for passage in search.PASSAGES:
            marked = search.highlight(passage.text, search.words_of(query))
            assert re.sub(r'</?mark>', '', marked) == passage.text
