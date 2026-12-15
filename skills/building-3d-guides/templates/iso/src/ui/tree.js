// Course tree: chapters with done counts, lessons with a tick when every step was seen.
import { icon } from '@core/icons.js';
import { esc } from '../iso/primitives.js';

/** Draw the tree. open: Set of chapter ids shown open. onToggle(chapterId). */
export function renderTree(container, { course, lessons, currentId, progress, open, onToggle }) {
  container.innerHTML = course.chapters.map((chapter) => {
    const ids = chapter.lessons.map((lesson) => lesson.id);
    const done = progress.count(ids);
    const isOpen = open.has(chapter.id);
    const items = lessons.filter((lesson) => lesson.chapter.id === chapter.id).map((lesson) => {
      const current = lesson.id === currentId;
      const finished = progress.has(lesson.id);
      return `<li><a class="tree-lesson${current ? ' current' : ''}${finished ? ' done' : ''}" href="#/${esc(lesson.id)}/1" data-lesson="${esc(lesson.id)}"${current ? ' aria-current="page"' : ''}>`
        + `<span class="tree-dot">${finished ? icon('check', 14) : ''}</span><span>${esc(lesson.title)}</span></a></li>`;
    }).join('');
    return `<div class="tree-chapter${isOpen ? ' open' : ''}">`
      + `<button class="tree-chapter-btn" data-chapter="${esc(chapter.id)}" aria-expanded="${isOpen}">`
      + `<span class="tree-chevron">${icon('chevronRight', 14)}</span><span class="tree-chapter-name">${esc(chapter.number)}. ${esc(chapter.title)}</span>`
      + `<span class="tree-chapter-count">${done}/${ids.length}</span></button>`
      + `<ul class="tree-lessons"${isOpen ? '' : ' hidden'}>${items}</ul></div>`;
  }).join('');
  for (const button of container.querySelectorAll('[data-chapter]')) {
    button.addEventListener('click', () => onToggle(button.dataset.chapter));
  }
}
