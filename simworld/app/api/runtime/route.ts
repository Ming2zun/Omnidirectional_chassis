export const dynamic = 'force-dynamic';

export function GET() {
  return Response.json({mode: process.env.COTTON_SIM_MODE === 'ros' ? 'ros' : 'standalone'},
    {headers: {'Cache-Control': 'no-store'}});
}
