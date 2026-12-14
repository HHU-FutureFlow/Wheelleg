// 轮腿侧视示意，仅用于示例入口和空白页。连杆随动效整体显现，不表示机构尺寸或仿真轨迹。
export function WheelLeg() {
  return <svg className="wheel-leg" viewBox="0 0 318 216" fill="none" stroke="currentColor"
    strokeWidth="2" strokeLinejoin="round" aria-hidden="true">
    <g strokeWidth="1" opacity=".34">
      <path d="M8 195H306M28 202h144m54 0h47M132 8H298M46 28H9m37 42H9M20 16v70M285 16v150"/>
      <path d="m15 33 10-10m-10 52 10-10m255-38 10-10m-10 154 10-10"/>
      <circle cx="186" cy="141" r="70" strokeDasharray="75 8 4 10"/>
      {Array.from({length:17},(_,i)=><path key={i} d="m0 194 6-8" transform={`translate(${22+6*i} 0)`}/>)}
    </g>
    <g fill="var(--panel)">
      <path d="m49 27 18-11h44l7 9h91l10 9v27l-11 10H59L42 54V36Z"/>
      <path d="M78 27h55l9 9h62v18l-14 10H58L47 52V38h22Z" fill="currentColor"/>
      <path d="M120 23V12h61l8 11m-60-4h39m54 18h9v17h-9M34 39h8v12h-8z"/>
      <path d="M65 30h33L87 42H53z" fill="var(--accent)"/>
      <path d="M90 53 44 96l4 12 105 44 14-8-13-14-85-33 41-33z"/>
      <path d="m60 104 97 39m-78-19 56 25m-68-40 6-6 51 20"/>
      <g transform="translate(186 141)">
        <circle r="53" fill="currentColor"/>
        <circle r="46" stroke="var(--panel)" strokeWidth="5" strokeDasharray="1 6.22"/>
        <circle r="39"/>
        <circle r="34" strokeWidth="3"/>
        {Array.from({length:10},(_,i)=><path key={i} transform={`rotate(${i*36})`} d="m-4-28 11 1-7 14-6-3Z" fill="currentColor"/>)}
        <circle r="13"/>
      </g>
      <path d="m169 47 83 40-62 61-13-9 51-48-69-25z"/>
      <path d="m177 57 62 30-40 41-6 1 40-40-56-26Z" fill="currentColor"/>
      <path d="m105 55 55-3 14 14-60 3Z" fill="var(--accent)"/>
      {[[52,100,12],[95,59,21],[165,56,21],[240,90,13],[186,141,13]].map(([x,y,r])=>
        <g key={x} transform={`translate(${x} ${y})`}>
          <circle r={r} strokeWidth="3"/><circle r={r-5}/><circle r="4" fill="currentColor"/>
          {r>14&&<path d="M-9-1a9 9 0 0 1 18 0m-22 9h4m18 0h4"/>}
        </g>)}
    </g>
  </svg>;
}
