"""The guide: a side panel on the left, next to the 3D view. While something is typed in its search
box, the matching passages are shown in place of the pages."""

from typing import Callable

from revised_planning_client_py.planning_web import guide_search, help_text, pipeline_guide

WIDTH = 420  # pixels


def _page(gui, title: str, text) -> None:
    """A closed folder with the text, or with a closed folder for each sub-page."""
    with gui.add_folder(title, expand_by_default=False):
        if isinstance(text, str):
            gui.add_markdown(text)
            return
        for sub_title, sub_text in text:
            _page(gui, sub_title, sub_text)


class GuidePanel:
    def __init__(self, server, pipeline: str, post: Callable):
        """``post(function)``: run it on the UI thread."""
        gui = server.gui
        panel = server.gui.add_panel()
        with panel.add_tab('Guide'):
            self.search_txt = gui.add_text('Search', '', hint='Searches every page of this guide. You can '
                                           'paste an error message.')
            self.clear_btn = gui.add_button('Clear search', color='gray', visible=False)
            self.results_md = gui.add_markdown('', visible=False)
            self.pages_box = gui.add_folder(None)  # no frame: only to hide the pages at once
        with self.pages_box:
            gui.add_markdown(help_text.INTRO)
            for title, text in help_text.SECTIONS[:help_text.BEFORE_PIPELINES]:
                _page(gui, title, text)
            with gui.add_folder('Which pipeline?', expand_by_default=False):
                gui.add_markdown(pipeline_guide.CHOOSE)
                with gui.add_folder('The selected pipeline', expand_by_default=False):
                    self._name_md = gui.add_markdown('')
                    self._card_md = gui.add_markdown('')
                for name in pipeline_guide.CARDS:
                    with gui.add_folder(name, expand_by_default=False):
                        gui.add_markdown(pipeline_guide.card(name))
                with gui.add_folder('The steps', expand_by_default=False):
                    gui.add_markdown(pipeline_guide.STEPS)
                with gui.add_folder('Variants', expand_by_default=False):
                    gui.add_markdown(pipeline_guide.VARIANTS)
            for title, text in help_text.SECTIONS[help_text.BEFORE_PIPELINES:]:
                _page(gui, title, text)

        @self.search_txt.on_update
        def _(event):
            if event.client is not None:
                post(self.search)

        self.clear_btn.on_click(lambda _event: post(self.clear))
        panel.dock_left()
        panel.set_width(WIDTH)
        panel.minimize()
        self._shown = ''
        self.show(pipeline)

    def search(self) -> None:
        """Shows what matches the box as it is now."""
        text = guide_search.results_markdown(self.search_txt.value)
        if self.results_md.content != text:
            self.results_md.content = text
        self.results_md.visible = bool(text)
        self.pages_box.visible = not text
        self.clear_btn.visible = bool(self.search_txt.value)

    def clear(self) -> None:
        self.search_txt.value = ''
        self.search()

    def show(self, pipeline: str) -> None:
        if pipeline == self._shown:
            return
        self._shown = pipeline
        self._name_md.content = f'**{pipeline}**'
        self._card_md.content = pipeline_guide.selected_card(pipeline)
