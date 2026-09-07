import type {Metadata} from 'next';
import './globals.css';
export const metadata:Metadata={title:'棉田 · 自动驾驶试验场',description:'高地隙四轮独立转向与驱动农用车的三维棉田仿真与代码控制原型'};
export default function Layout({children}:{children:React.ReactNode}){return <html lang="zh-CN"><body>{children}</body></html>}
