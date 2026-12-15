// The course: chapters of lessons. Replace with your own; keep the shape (tests check it).
import { actions } from './lessons/actions.js';
import { executors } from './lessons/executors.js';
import { nodesTopics } from './lessons/nodesTopics.js';
import { qos } from './lessons/qos.js';
import { services } from './lessons/services.js';
import { tf } from './lessons/tf.js';

export const course = {
  id: 'ros2-blocks',
  title: 'ROS 2 in Blocks',
  tagline: 'ROS 2 (Jazzy) ideas, one step at a time',
  storageKey: 'ros2-blocks:progress',
  chapters: [
    { id: 'messages', number: '01', title: 'Messages', lessons: [nodesTopics, qos, services, actions] },
    { id: 'runtime', number: '02', title: 'Frames and Time', lessons: [tf, executors] },
  ],
};

/** Flat lesson list with chapter, index in chapter and global index. */
export const lessons = course.chapters.flatMap((chapter) => chapter.lessons.map((lesson, index) => ({
  ...lesson, chapter, indexInChapter: index,
}))).map((lesson, index) => ({ ...lesson, index }));

/** Lesson by id, or undefined. */
export function lessonById(id) {
  return lessons.find((lesson) => lesson.id === id);
}
